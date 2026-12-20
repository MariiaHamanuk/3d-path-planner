#pragma once

#include "core/communication.hpp"
#include "core/logging.hpp"
#include "core/types.hpp"
#include "planning/local/trajectory_planner_report.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <format>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>

namespace path3d {

/**
 * @brief Logs the events of a flight that tell why it went wrong, from the local planner's
 * reports and the requests it sends. Times are sim time since the first report.
 */
class FlightLog : public LogConsumer {
public:
	/// Thresholds of the warnings.
	struct Limits {
		double close = 0.5;         ///< nearer to an occupied voxel than this is "close", m
		TimeSec old_map = 0.5;      ///< a map older than this is "old" while the drone moves, s
		double blind_angle = 0.6;   ///< moving this far off the camera axis is "blind", rad (the camera sees +-0.52)
		double moving_speed = 1.0;  ///< at this speed or more the drone is moving (for "blind" and "old map"), m/s
	};

	FlightLog(Topic<TrajectoryPlannerReport>& reports, Topic<ReplanRequest>& requests, Limits limits)
	    : m_reports(reports.subscribe_queue(1024)), m_requests(requests.subscribe_queue(64)), m_limits(limits) {}

	/// Logs the events since the last call.
	void process() override {
		using namespace std::chrono_literals;
		while (auto request = m_requests->pop(0ms)) {
			m_request_stamps[request->id] = request->stamp;
			log(request->stamp, LogLevel::Info,
			    std::format("request #{} ({}) from ({:.1f} {:.1f} {:.1f})", request->id, to_string(request->reason), request->position.x(),
			                request->position.y(), request->position.z()));
		}
		while (auto report = m_reports->pop(0ms)) take(*report);
	}

	/// One line about now.
	void status(const Eigen::Vector3d& goal) const {
		if (!m_last) return;
		const TrajectoryPlannerReport& r = *m_last;
		log(r.stamp, LogLevel::Info,
		    std::format("goal in {:.1f} m | {}, commanded {:.1f} m/s, flying {:.1f} m/s, {:.2f} m from the plan | map age {:.2f} s | clearance {}",
		                (r.position - goal).norm(), to_string(r.state), r.velocity.norm(), r.actual_velocity.norm(), r.tracking_error, r.map_age,
		                format_distance(r.clearance)));
	}

	/// The planner has brought the drone to the goal.
	bool arrived() const { return m_last && m_last->state == TrajectoryPlannerState::Arrived; }

	TimeSec duration() const { return m_last ? time(m_last->stamp) : 0.0; }

	/// What happened over the whole flight.
	void summary() const {
		const std::string line = std::format(
		    "summary: {} blocked ({} emergency stops), closest to an obstacle {}, oldest map {:.2f} s, {} cycles flying blind, "
		    "{} plan restarts from the real drone (farthest {:.2f} m from the plan)\n",
		    m_blocked_count, m_emergency_count, format_distance(m_closest), m_oldest_map, m_blind_cycles, m_resync_count, m_worst_tracking);
		std::fputs(line.c_str(), stdout);
		std::fflush(stdout);
	}

private:
	static double degrees(double radians) { return radians * 180.0 / std::numbers::pi; }

	void take(const TrajectoryPlannerReport& r) {
		if (!m_start) m_start = r.stamp;
		const double speed = r.velocity.norm();

		if (r.route) {
			const auto sent = m_request_stamps.find(r.route_request_id);
			const std::string waited = sent == m_request_stamps.end() ? "" : ", " + format_seconds(r.stamp - sent->second) + " after the request";
			log(r.stamp, LogLevel::Info,
			    std::format("answer #{}: {}, {} waypoints{}", r.route_request_id, *r.route == PlanStatus::Ok ? "ok" : "FAILED", r.route_waypoints, waited));
		}
		if (!m_last || m_last->state != r.state) {
			log(r.stamp, LogLevel::Info, std::format("state: {} -> {}", m_last ? to_string(m_last->state) : "start", to_string(r.state)));
		}

		const bool was_blocked = m_last && m_last->blocked;
		if (r.blocked && !was_blocked) {
			++m_blocked_count;
			m_blocked_since = r.stamp;
			log(r.stamp, LogLevel::Warning,
			    std::format("BLOCKED: margin {} ahead, obstacle {} ahead, speed {:.1f} m/s needs {:.1f} m to brake, map age {:.2f} s, camera {:.0f} deg off the motion",
			                format_distance(r.margin_distance), format_distance(r.obstacle_distance), speed, r.braking_distance, r.map_age, degrees(r.yaw_error)));
		}
		if (r.emergency && !(m_last && m_last->emergency)) {
			++m_emergency_count;
			log(r.stamp, LogLevel::Error,
			    std::format("EMERGENCY STOP: obstacle {} ahead, margin {} ahead, speed {:.1f} m/s needs {:.1f} m to brake", format_distance(r.obstacle_distance),
			                format_distance(r.margin_distance), speed, r.braking_distance));
		}
		if (!r.blocked && was_blocked) log(r.stamp, LogLevel::Info, std::format("path ahead free again after {}", format_seconds(r.stamp - m_blocked_since)));

		m_worst_tracking = std::max(m_worst_tracking, r.tracking_error);
		if (r.resynced) {
			++m_resync_count;
			if (!(m_last && m_last->resynced)) {
				log(r.stamp, LogLevel::Warning,
				    std::format("RESYNC: the drone is {:.2f} m from the plan and flies {:.1f} m/s (planned {:.1f} m/s): planning from the drone", r.tracking_error,
				                r.actual_velocity.norm(), m_last ? m_last->velocity.norm() : 0.0));
			}
		}

		m_closest = std::min(m_closest, r.clearance);
		const bool close = r.clearance < m_limits.close;
		if (close && !m_close) {
			m_close_min = r.clearance;
			log(r.stamp, LogLevel::Warning, std::format("CLOSE: {:.2f} m from an occupied voxel at {:.1f} m/s ({})", r.clearance, speed, to_string(r.state)));
		}
		if (close) m_close_min = std::min(m_close_min, r.clearance);
		if (!close && m_close) log(r.stamp, LogLevel::Info, std::format("away from the obstacle again; nearest was {:.2f} m", m_close_min));
		m_close = close;

		/// the map's stamp is its last change: while the drone hovers and sees nothing new it only ages
		const bool moving = r.actual_velocity.norm() >= m_limits.moving_speed;
		if (moving) m_oldest_map = std::max(m_oldest_map, r.map_age);
		const bool old_map = moving && r.map_age > m_limits.old_map;
		if (old_map && !m_old_map) log(r.stamp, LogLevel::Warning, std::format("OLD MAP: planning on a map {:.2f} s old", r.map_age));
		m_old_map = old_map;

		const bool blind = speed >= m_limits.moving_speed && r.yaw_error > m_limits.blind_angle;
		if (blind) ++m_blind_cycles;
		if (blind && !m_blind) {
			log(r.stamp, LogLevel::Warning, std::format("FLYING BLIND: moving {:.0f} deg off where the camera looks, at {:.1f} m/s", degrees(r.yaw_error), speed));
		}
		m_blind = blind;

		m_last = r;
	}

	void log(TimeSec stamp, LogLevel level, std::string_view text) const { print_log(time(stamp), level, text); }

	double time(TimeSec stamp) const { return stamp - m_start.value_or(stamp); }

	std::shared_ptr<BoundedQueue<TrajectoryPlannerReport>> m_reports;
	std::shared_ptr<BoundedQueue<ReplanRequest>> m_requests;
	Limits m_limits;

	std::optional<TimeSec> m_start;
	std::optional<TrajectoryPlannerReport> m_last;
	std::map<std::uint64_t, TimeSec> m_request_stamps;
	TimeSec m_blocked_since = 0.0;
	bool m_close = false;
	bool m_old_map = false;
	bool m_blind = false;
	double m_close_min = TrajectoryPlannerReport::kNone;

	std::size_t m_blocked_count = 0;
	std::size_t m_emergency_count = 0;
	std::size_t m_blind_cycles = 0;
	std::size_t m_resync_count = 0;
	double m_worst_tracking = 0.0;
	double m_closest = TrajectoryPlannerReport::kNone;
	TimeSec m_oldest_map = 0.0;
};

}
