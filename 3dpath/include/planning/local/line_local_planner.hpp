#pragma once

#include "mapping/log_odds_grid_map.hpp"
#include "pipeline/clients.hpp"
#include "planning/core/local_planner.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

namespace path3d {

/**
 * @brief The simplest local planner: flies along the line of the global path at a constant speed.
 *
 * Every cycle it finds where the drone is on the line and plans the next `horizon` seconds from
 * there, so a drone that drifted sideways is pulled back onto the line. If an obstacle is on the
 * planned part of the line, it publishes nothing (the commander then holds the position) and asks
 * for a new path.
 *
 * Tutorial: docs/tutorial_line_planner.md.
 */
class LineLocalPlanner : public LocalPlanner<LogOddsGridMap> {
public:
	/**
	 * @param map The planner's copy of the map.
	 * @param uav Access to the drone pose.
	 * @param speed Cruise speed along the line, m/s.
	 * @param horizon How far ahead each trajectory reaches, s.
	 * @param step Time between the points of a trajectory, s.
	 */
	LineLocalPlanner(MapClient<LogOddsGridMap>& map, UavClient& uav, double speed = 2.0,
	                 double horizon = 2.0, double step = 0.1)
	    : LocalPlanner(map, uav), m_speed(speed), m_horizon(horizon), m_step(step) {}

	LocalStep plan(const GlobalPath* new_route) override {
		const StampedPose pose = *m_uav.pose();

		const auto has_length = [](const GlobalPath& r) { return (r.waypoints.back() - r.waypoints.front()).norm() > 1e-6; };
		if (new_route && new_route->status == PlanStatus::Ok && new_route->waypoints.size() >= 2 && has_length(*new_route)) {
			m_start = new_route->waypoints.front();
			m_goal = new_route->waypoints.back();
			m_has_route = true;
		}
		if (!m_has_route) return {request(pose, ReplanReason::NoPath), std::nullopt};

		const Eigen::Vector3d line = m_goal - m_start;
		const double length = line.norm();
		const Eigen::Vector3d direction = line / length;
		const double yaw = std::atan2(direction.y(), direction.x());

		// how far along the line the drone is
		const double progress = std::clamp((pose.pose.position - m_start).dot(direction), 0.0, length);

		Trajectory trajectory;
		trajectory.stamp = pose.stamp;
		const auto steps = std::llround(m_horizon / m_step);
		for (long long k = 0; k <= steps; ++k) {
			const double t = static_cast<double>(k) * m_step;
			const double travelled = std::min(progress + m_speed * t, length);
			Setpoint point;
			point.stamp = pose.stamp + t;
			point.position = m_start + direction * travelled;
			if (travelled < length) point.velocity = direction * m_speed;
			point.yaw = yaw;
			if (m_map.map().occupancy(point.position) == Occupancy::Occupied) {
				return {request(pose, ReplanReason::Blocked), std::nullopt};
			}
			trajectory.points.push_back(point);
		}
		return {std::nullopt, std::move(trajectory)};
	}

private:
	static ReplanRequest request(const StampedPose& pose, ReplanReason reason) {
		return {.stamp = pose.stamp, .reason = reason, .position = pose.pose.position};
	}

	double m_speed;
	double m_horizon;
	double m_step;
	bool m_has_route = false;
	Eigen::Vector3d m_start = Eigen::Vector3d::Zero();
	Eigen::Vector3d m_goal = Eigen::Vector3d::Zero();
};

}
