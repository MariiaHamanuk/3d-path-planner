#pragma once

#include "core/types.hpp"
#include "mapping/map_view.hpp"
#include "pipeline/clients.hpp"
#include "planning/search_spaces/continuous_search_space.hpp"
#include "profiling/scoped_timer.hpp"
#include "planning/core/local_planner.hpp"
#include "planning/local/smoothed_path.hpp"
#include "planning/local/trajectory_planner_report.hpp"
#include "planning/local/velocity_estimator.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace path3d {

/**
 * @brief Settings of the TrajectoryLocalPlanner, in m, s (sim time), rad.
 *
 * Keep speeds and accelerations well inside what ArduPilot can fly (WPNAV_ACCEL, PSC_JERK_*),
 * or it flies the trajectory late and overshoots every stop.
 */
struct TrajectoryLocalPlannerConfig {
	// Motion
	double max_speed = 5.0;
	double max_acceleration = 2.5;
	double emergency_deceleration = 4.5;    ///< braking for an obstacle found too close
	double emergency_clearance = 0.3;       ///< an emergency stop ends this far before the obstacle
	double max_lateral_acceleration = 2.0;  ///< in turns: v <= sqrt(a * radius)
	double max_vertical_speed = 2.0;
	double max_yaw_rate = 1.0;
	TimeSec horizon = 3.0;                  ///< length of each trajectory
	TimeSec step = 0.1;                     ///< between trajectory points

	// Path smoothing
	double path_step = 0.25;
	double corner_radius = 2.0;

	// Obstacles
	double margin = 0.5;           ///< below global_margin, at most caution_margin
	bool unknown_is_free = true;
	double global_margin = 1.0;    ///< smoothing keeps it, requests start there
	double check_distance = 30.0;
	double stop_buffer = 1.0;      ///< stop this far before the blocked point
	double caution_margin = 1.5;   ///< closer to an obstacle, fly at most caution_speed
	double caution_speed = 2.5;
	TimeSec replan_lead = 1.0;     ///< a Blocked request starts this far ahead on the plan

	// Camera
	double camera_half_fov = 0.5;  ///< flying further off the camera axis is blind
	double blind_speed = 0.7;
	double yaw_lookahead = 2.0;    ///< look at the path this far ahead

	// Tracking the real drone
	double resync_distance = 1.0;     ///< further from the plan: replan from the real drone
	double resync_speed = 1.0;        ///< faster or slower than the plan: same
	TimeSec velocity_window = 0.1;
	double settled_speed = 0.3;       ///< slower counts as stopped
	double deviation_distance = 2.0;  ///< further from the path: ask for a new one (Deviated)
	double projection_window = 3.0;   ///< resync searches the path this far back and ahead
	double join_tolerance = 0.5;      ///< a new route starting this close is joined to the current path
	double goal_tolerance = 0.4;

	// Recovery
	TimeSec replan_backoff = 1.0;  ///< wait after a useless answer before asking again
	double escape_speed = 0.5;     ///< out of an obstacle's margin
	double escape_radius = 2.5;
	double escape_step = 0.25;
};

/**
 * @brief Flies a smoothed GlobalPath with a speed profile and stops for obstacles on its own.
 *
 * - A new route is joined to the current path, shortened, its corners rounded, and sampled every
 *   `path_step`, keeping `global_margin` from obstacles.
 * - Every cycle continues the previous plan, so motion stays continuous; if the real drone drifts
 *   too far, the plan restarts from where it really is.
 * - It brakes `stop_buffer` before a blocked point without waiting for the global planner, then
 *   hovers and asks for a new route, from a point with `global_margin` (escaping slowly if needed).
 * - It always returns a trajectory, a hover if nothing else.
 * - The map needs a real ball query (BallOccupancyMap): a point free with a larger margin must be
 *   free with a smaller one.
 */
template <class M>
    requires ReplicatedMap<M> && BallOccupancyMap<M> && GridMap<M>
class TrajectoryLocalPlanner : public LocalPlanner<M> {
public:
	/// @param reports Where to publish a report of every cycle; null for none.
	TrajectoryLocalPlanner(MapClient<M>& map, UavClient& uav, TrajectoryLocalPlannerConfig config = {},
	                       Topic<TrajectoryPlannerReport>* reports = nullptr)
	    : LocalPlanner<M>(map, uav),
	      m_config(config),
	      m_reports(reports),
	      m_velocity(config.velocity_window) {
		if (config.margin >= config.global_margin || config.margin > config.caution_margin ||
		    config.emergency_deceleration < config.max_acceleration || config.step <= 0.0 || config.horizon < config.step ||
		    config.velocity_window <= 0.0) {
			throw std::invalid_argument("TrajectoryLocalPlannerConfig: need margin < global_margin, margin <= caution_margin, "
			                            "emergency_deceleration >= max_acceleration, 0 < step <= horizon, velocity_window > 0");
		}
		m_point_count = static_cast<std::size_t>(std::llround(config.horizon / config.step)) + 1;
		const int reach = static_cast<int>(std::floor(m_config.escape_radius / m_config.escape_step));
		for (int dx = -reach; dx <= reach; ++dx) {
			for (int dy = -reach; dy <= reach; ++dy) {
				for (int dz = -reach; dz <= reach; ++dz) {
					const Eigen::Vector3d offset = Eigen::Vector3i(dx, dy, dz).cast<double>() * m_config.escape_step;
					if ((dx != 0 || dy != 0 || dz != 0) && offset.norm() <= m_config.escape_radius) m_escape_offsets.push_back(offset);
				}
			}
		}
		std::stable_sort(m_escape_offsets.begin(), m_escape_offsets.end(),
		                 [](const Eigen::Vector3d& a, const Eigen::Vector3d& b) { return a.squaredNorm() < b.squaredNorm(); });
	}

	LocalStep plan(const GlobalPath* new_route) override {
		profiling::ScopedTime timer("local_planner::plan");
		const StampedPose pose = *this->m_uav.pose();
		if (!m_yaw) m_yaw = yaw_of(pose.pose.orientation);
		m_velocity.add(pose.stamp, pose.pose.position);
		m_report = TrajectoryPlannerReport{};
		m_report.stamp = pose.stamp;
		m_report.position = pose.pose.position;
		m_report.map_age = pose.stamp - this->m_map.map().stamp;
		if (m_velocity.velocity()) m_report.actual_velocity = *m_velocity.velocity();
		if (new_route) take_route(*new_route, pose);

		LocalStep step = run(pose);
		if (m_reports) publish_report(pose, step);
		return step;
	}

	/// Changes only in plan(): do not read it while a thread runs the planner.
	TrajectoryPlannerState state() const { return m_state; }

	/// The smoothed path being flown; empty before the first route.
	const std::vector<Eigen::Vector3d>& path() const { return m_path.points(); }

private:
	static constexpr double kMinLength = SmoothedPath::kMinLength;
	static constexpr double kStopSnap = 0.01;
	/// At rest below this. Not 0: with a real-time factor below 1 the plan is interpolated between
	/// a moving and a resting point and only nears 0.
	static constexpr double kRestSpeed = 0.05;
	static constexpr double kMovingSpeed = 0.3;      ///< the report has no yaw_error below this sideways speed
	static constexpr double kClearanceRadius = 3.0;
	static constexpr double kFreshRoute = 1.0;       ///< a route blocked within this was useless
	static constexpr TimeSec kNever = -std::numeric_limits<TimeSec>::infinity();

	struct MotionState {
		TimeSec t = 0.0;
		double s = 0.0;
		double v = 0.0;
		double yaw = 0.0;
	};

	struct Ahead {
		std::optional<double> margin_s;  ///< first point inside the margin
		std::optional<double> hit_s;     ///< first point in an occupied voxel
		std::vector<double> cap;
	};

	/// Drops the escape target; the hover point is kept.
	void enter(TrajectoryPlannerState state) {
		m_state = state;
		m_escape_target.reset();
		m_route_checked = false;
	}

	LocalStep run(const StampedPose& pose) {
		switch (m_state) {
			case TrajectoryPlannerState::Waiting:
				return ask_for_route(pose);
			case TrajectoryPlannerState::Following:
				return follow(pose);
			case TrajectoryPlannerState::Escaping:
				return escape(pose);
			case TrajectoryPlannerState::Arrived:
				break;
		}
		return hover(pose);
	}

	void publish_report(const StampedPose& pose, const LocalStep& step) {
		m_report.state = m_state;
		m_report.path = m_path.shared_points();
		m_report.clearance = clearance(pose.pose.position);
		if (step.trajectory && !step.trajectory->points.empty()) m_report.velocity = step.trajectory->points.front().velocity;
		const Eigen::Vector3d& motion = m_velocity.velocity().value_or(m_report.velocity);
		const Eigen::Vector2d sideways = motion.head<2>();
		if (sideways.norm() > kMovingSpeed) {
			m_report.yaw_error = std::abs(wrap_angle(std::atan2(sideways.y(), sideways.x()) - yaw_of(pose.pose.orientation)));
		}
		m_reports->publish(std::move(m_report));
	}

	/// Distance to the surface of the nearest occupied voxel within kClearanceRadius.
	double clearance(const Eigen::Vector3d& position) const {
		const M& map = this->m_map.map();
		const int reach = static_cast<int>(std::ceil(kClearanceRadius / map.resolution()));
		const Eigen::Vector3i center = map.index_of(position);
		double nearest = TrajectoryPlannerReport::kNone;
		for (int dx = -reach; dx <= reach; ++dx) {
			for (int dy = -reach; dy <= reach; ++dy) {
				for (int dz = -reach; dz <= reach; ++dz) {
					const Eigen::Vector3i index = center + Eigen::Vector3i(dx, dy, dz);
					if (map.occupancy_at(index) != Occupancy::Occupied) continue;
					const Eigen::Vector3d gap = ((position - map.center_of(index)).cwiseAbs().array() - 0.5 * map.resolution()).cwiseMax(0.0);
					nearest = std::min(nearest, gap.norm());
				}
			}
		}
		return nearest;
	}

	void take_route(const GlobalPath& route, const StampedPose& pose) {
		profiling::ScopedTime timer("local_planner::take_route");
		m_report.route = route.status;
		m_report.route_request_id = route.request_id;
		m_report.route_waypoints = route.waypoints.size();
		const std::vector<Eigen::Vector3d>& waypoints = route.waypoints;
		const auto apart = [](const Eigen::Vector3d& a, const Eigen::Vector3d& b) { return (b - a).norm() > kMinLength; };
		if (route.status != PlanStatus::Ok || std::adjacent_find(waypoints.begin(), waypoints.end(), apart) == waypoints.end()) {
			m_request_after = pose.stamp + m_config.replan_backoff;
			return;
		}

		MotionState start{pose.stamp, 0.0, 0.0, *m_yaw};
		std::vector<Eigen::Vector3d> raw;
		if (m_state == TrajectoryPlannerState::Following) {
			const MotionState now = current_state(pose);
			start = {pose.stamp, 0.0, now.v, now.yaw};
			raw = path_to_join(now.s, waypoints.front());
		} else {
			raw.push_back(m_hold ? m_hold->position : pose.pose.position);
		}
		for (const Eigen::Vector3d& waypoint : waypoints) {
			if ((waypoint - raw.back()).norm() > kMinLength) raw.push_back(waypoint);
		}

		set_path(raw);
		m_plan = {start};
		enter(TrajectoryPlannerState::Following);
		m_hold.reset();
		m_request_after = kNever;
	}

	std::vector<Eigen::Vector3d> path_to_join(double s, const Eigen::Vector3d& target) const {
		std::vector<Eigen::Vector3d> raw{m_path.position_at(s)};
		const auto [at, last] = m_path.range(s, s + m_config.check_distance);
		const std::size_t first = at + 1;
		const std::vector<Eigen::Vector3d>& points = m_path.points();
		std::optional<std::size_t> join;
		double nearest = m_config.join_tolerance;
		for (std::size_t i = first; i < last; ++i) {
			const double distance = (points[i] - target).norm();
			if (distance <= nearest) {
				nearest = distance;
				join = i;
			}
		}
		if (join) raw.insert(raw.end(), points.begin() + static_cast<std::ptrdiff_t>(first), points.begin() + static_cast<std::ptrdiff_t>(*join));
		return raw;
	}

	void set_path(const std::vector<Eigen::Vector3d>& raw) {
		const ContinuousSearchSpace<M> space = free_space(m_config.global_margin);
		const auto segment_free = [&](const Eigen::Vector3d& a, const Eigen::Vector3d& b) { return space.segment_free(a, b); };
		m_path = SmoothedPath(raw, segment_free, m_config.path_step, m_config.corner_radius);
		m_path_limit = path_limits();
	}

	/// From the slope and the curvature of the path at every point.
	std::vector<double> path_limits() const {
		const std::vector<Eigen::Vector3d>& p = m_path.points();
		std::vector<double> limit(p.size(), m_config.max_speed);
		for (std::size_t i = 0; i + 1 < p.size(); ++i) {
			const Eigen::Vector3d out = p[i + 1] - p[i];
			const double climb = std::abs(out.normalized().z());
			if (climb > kMinLength) limit[i] = std::min(limit[i], m_config.max_vertical_speed / climb);
			if (i == 0) continue;
			const Eigen::Vector3d in = p[i] - p[i - 1];
			const double curvature = std::atan2(in.cross(out).norm(), in.dot(out)) / (0.5 * (in.norm() + out.norm()));
			if (curvature > kMinLength) limit[i] = std::min(limit[i], std::sqrt(m_config.max_lateral_acceleration / curvature));
		}
		return limit;
	}

	LocalStep follow(const StampedPose& pose) {
		profiling::ScopedTime timer("local_planner::follow");
		MotionState state = current_state(pose);
		const Eigen::Vector3d& position = pose.pose.position;

		// the real drone is somewhere else, or faster or slower - plan from where it really is
		const double offset = (m_path.position_at(state.s) - position).norm();
		m_report.tracking_error = offset;
		const auto& measured = m_velocity.velocity();
		const double along = measured ? std::max(0.0, measured->dot(m_path.tangent_at(state.s))) : state.v;
		if (offset > m_config.resync_distance || std::abs(along - state.v) > m_config.resync_speed) {
			state.s = m_path.closest_s(position, state.s - m_config.projection_window, state.s + m_config.projection_window);
			if ((m_path.position_at(state.s) - position).norm() > m_config.deviation_distance) {
				enter(TrajectoryPlannerState::Waiting);
				m_reason = ReplanReason::Deviated;
				return ask_for_route(pose);
			}
			if (measured) state.v = std::min(std::max(0.0, measured->dot(m_path.tangent_at(state.s))), m_config.max_speed);
			state.yaw = yaw_of(pose.pose.orientation);
			m_report.resynced = true;
		}

		const bool settled = m_velocity.speed() <= m_config.settled_speed;
		const bool at_end = m_path.length() - state.s <= kStopSnap && state.v <= kRestSpeed;
		if (at_end && settled && (position - m_path.points().back()).norm() <= m_config.goal_tolerance) {
			enter(TrajectoryPlannerState::Arrived);
			m_hold = Setpoint{.position = m_path.points().back(), .yaw = state.yaw};
			return hover(pose);
		}

		Ahead ahead = look_ahead(state.s);
		const double stop_s = ahead.margin_s ? std::max(state.s, *ahead.margin_s - m_config.stop_buffer) : m_path.length();
		const double hard_s = ahead.hit_s ? std::max(stop_s, *ahead.hit_s - m_config.emergency_clearance) : m_path.length();
		// too close to stop at stop_s with max_acceleration - brake harder, at most up to hard_s
		const double braking = braking_distance(state.v);
		const bool emergency = ahead.margin_s && braking > stop_s - state.s + kStopSnap;
		const double end_s = emergency ? hard_s : stop_s;
		m_report.braking_distance = braking;
		if (ahead.margin_s) {
			m_report.blocked = true;
			m_report.margin_distance = *ahead.margin_s - state.s;
			m_report.emergency = emergency;
			m_report.stop_point = m_path.position_at(end_s);
		}
		if (ahead.hit_s) m_report.obstacle_distance = *ahead.hit_s - state.s;

		plan_motion(pose.stamp, state, speed_limits(std::move(ahead.cap), stop_s), stop_s, end_s, emergency);
		Trajectory trajectory = to_trajectory(pose.stamp);
		m_yaw = trajectory.points.front().yaw;

		const bool fresh_route = !m_route_checked && state.s < kFreshRoute;
		m_route_checked = true;
		if (!ahead.margin_s) return {std::nullopt, std::move(trajectory)};

		m_reason = ReplanReason::Blocked;
		if (fresh_route && m_plan.back().v <= kRestSpeed) m_request_after = std::max(m_request_after, pose.stamp + m_config.replan_backoff);

		const bool stopped = m_plan.front().v <= kRestSpeed && m_plan.back().v <= 0.0 && m_plan.back().s - m_plan.front().s <= kStopSnap;
		if (stopped && settled) {
			enter(TrajectoryPlannerState::Waiting);
			return ask_for_route(pose);
		}
		std::optional<ReplanRequest> request;
		if (pose.stamp >= m_request_after) {
			if (const auto from = request_point()) request = ReplanRequest{.stamp = pose.stamp, .reason = m_reason, .position = *from};
		}
		return {std::move(request), std::move(trajectory)};
	}

	void plan_motion(TimeSec stamp, MotionState state, const std::vector<double>& limit, double stop_s, double end_s, bool emergency) {
		const double speed_up = m_config.max_acceleration * m_config.step;
		const double slow_down = (emergency ? m_config.emergency_deceleration : m_config.max_acceleration) * m_config.step;
		const double yaw_step = m_config.max_yaw_rate * m_config.step;
		m_plan.clear();
		for (std::size_t k = 0; k < m_point_count; ++k) {
			state.t = stamp + static_cast<double>(k) * m_config.step;
			m_plan.push_back(state);
			const double heading = m_path.heading_at(std::min(state.s + m_config.yaw_lookahead, m_path.length()), state.yaw);
			const double ahead = std::min(state.s + state.v * m_config.step, m_path.length());
			const double to_stop = std::sqrt(2.0 * m_config.max_acceleration * std::max(0.0, stop_s - ahead));
			double target = std::min(m_path.interpolate(limit, ahead), to_stop);
			if (std::abs(wrap_angle(heading - state.yaw)) > m_config.camera_half_fov) target = std::min(target, m_config.blind_speed);
			const double lowest = std::max(0.0, state.v - slow_down);
			const double highest = std::max(lowest, std::min(state.v + speed_up, m_config.max_speed));
			const double v_next = std::clamp(target, lowest, highest);
			state.s = state.s + 0.5 * (state.v + v_next) * m_config.step;
			if (state.s >= end_s - kStopSnap) {
				state.s = end_s;
				state.v = 0.0;
			} else {
				state.v = v_next;
			}
			state.yaw = turn_towards(state.yaw, heading, yaw_step);
		}
	}

	std::optional<Eigen::Vector3d> request_point() const {
		const std::size_t lead = std::min(m_plan.size() - 1, static_cast<std::size_t>(std::lround(m_config.replan_lead / m_config.step)));
		for (std::size_t i = lead + 1; i-- > 0;) {
			const Eigen::Vector3d point = m_path.position_at(m_plan[i].s);
			if (can_request_from(point)) return point;
		}
		return std::nullopt;
	}

	/// Asks every cycle; the thread drops repeats.
	LocalStep ask_for_route(const StampedPose& pose) {
		if (!can_request_from(pose.pose.position)) {
			enter(TrajectoryPlannerState::Escaping);
			return escape(pose);
		}
		return hover(pose, pose.stamp >= m_request_after);
	}

	/// A target reached while still not free (on the edge of the free space) is replaced.
	LocalStep escape(const StampedPose& pose) {
		profiling::ScopedTime timer("local_planner::escape");
		const Eigen::Vector3d& position = pose.pose.position;
		if (can_request_from(position)) {
			enter(TrajectoryPlannerState::Waiting);
			return ask_for_route(pose);
		}
		if (m_velocity.speed() > m_config.settled_speed && !m_escape_target) {
			return hover(pose);
		}
		const bool reached = m_escape_target && (*m_escape_target - position).norm() < 0.5 * m_config.escape_step;
		if (!m_escape_target || reached || !escape_free(position, *m_escape_target)) m_escape_target = find_escape_point(position);
		if (!m_escape_target) {
			return hover(pose, pose.stamp >= m_request_after);
		}
		m_hold.reset();
		return {std::nullopt, straight_trajectory(pose.stamp, position, *m_escape_target, m_config.escape_speed, *m_yaw)};
	}

	MotionState current_state(const StampedPose& pose) const {
		if (pose.stamp <= m_plan.front().t) return m_plan.front();
		const auto after = std::upper_bound(m_plan.begin(), m_plan.end(), pose.stamp,
		                                    [](TimeSec t, const MotionState& sample) { return t < sample.t; });
		if (after == m_plan.end()) return m_plan.back();
		const MotionState& a = *std::prev(after);
		const MotionState& b = *after;
		const double f = (pose.stamp - a.t) / (b.t - a.t);
		return {pose.stamp, a.s + f * (b.s - a.s), a.v + f * (b.v - a.v), wrap_angle(a.yaw + f * wrap_angle(b.yaw - a.yaw))};
	}

	/// One pass up to `check_distance`, largest ball first: a point free with `caution_margin` is free
	/// with every smaller margin, so in free space each point costs one query.
	Ahead look_ahead(double s) const {
		const ContinuousSearchSpace<M> caution = free_space(m_config.caution_margin);
		const ContinuousSearchSpace<M> margin = free_space(m_config.margin);
		const ContinuousSearchSpace<M> touching = free_space(0.0);
		const std::vector<Eigen::Vector3d>& points = m_path.points();
		const std::vector<double>& arc = m_path.arc_lengths();
		Ahead ahead;
		ahead.cap = m_path_limit;
		const auto [first, last] = m_path.range(s, s + m_config.check_distance);
		for (std::size_t i = first; i < last; ++i) {
			if (caution.is_free(points[i])) continue;
			ahead.cap[i] = std::min(ahead.cap[i], m_config.caution_speed);
			if (!ahead.margin_s && !margin.is_free(points[i])) ahead.margin_s = std::max(s, arc[i]);
			if (ahead.margin_s && !touching.is_free(points[i])) {
				ahead.hit_s = std::max(s, arc[i]);
				break;
			}
		}
		return ahead;
	}

	std::vector<double> speed_limits(std::vector<double> cap, double stop_s) const {
		const std::vector<double>& arc = m_path.arc_lengths();
		double next = 0.0;
		for (std::size_t i = arc.size(); i-- > 0;) {
			const double ds = i + 1 < arc.size() ? arc[i + 1] - arc[i] : 0.0;
			cap[i] = arc[i] >= stop_s ? 0.0 : std::min(cap[i], std::sqrt(next * next + 2.0 * m_config.max_acceleration * ds));
			next = cap[i];
		}
		return cap;
	}

	Trajectory to_trajectory(TimeSec stamp) const {
		Trajectory trajectory;
		trajectory.stamp = stamp;
		for (const MotionState& sample : m_plan) {
			trajectory.points.push_back(Setpoint{
			    .stamp = sample.t,
			    .position = m_path.position_at(sample.s),
			    .velocity = m_path.tangent_at(sample.s) * sample.v,
			    .yaw = sample.yaw,
			});
		}
		for (std::size_t k = 0; k + 1 < trajectory.points.size(); ++k) {
			trajectory.points[k].acceleration = (trajectory.points[k + 1].velocity - trajectory.points[k].velocity) / m_config.step;
		}
		return trajectory;
	}

	Trajectory straight_trajectory(TimeSec stamp, const Eigen::Vector3d& from, const Eigen::Vector3d& to, double speed, double yaw) const {
		const double distance = (to - from).norm();
		const Eigen::Vector3d direction = distance > kMinLength ? Eigen::Vector3d((to - from) / distance) : Eigen::Vector3d::Zero();
		Trajectory trajectory;
		trajectory.stamp = stamp;
		for (std::size_t k = 0; k < m_point_count; ++k) {
			const double t = static_cast<double>(k) * m_config.step;
			const double travelled = std::min(speed * t, distance);
			Setpoint point{.stamp = stamp + t, .position = from + direction * travelled, .yaw = yaw};
			if (travelled < distance) point.velocity = direction * speed;
			trajectory.points.push_back(point);
		}
		return trajectory;
	}

	/// The hover point is fixed once, so the drone does not slide with a drifting pose.
	LocalStep hover(const StampedPose& pose, bool ask = false) {
		if (!m_hold) m_hold = Setpoint{.position = pose.pose.position, .yaw = *m_yaw};
		std::optional<ReplanRequest> request;
		if (ask) request = ReplanRequest{.stamp = pose.stamp, .reason = m_reason, .position = pose.pose.position};
		return {std::move(request), straight_trajectory(pose.stamp, m_hold->position, m_hold->position, 0.0, m_hold->yaw)};
	}

	double braking_distance(double speed) const { return speed * speed / (2.0 * m_config.max_acceleration); }

	static double turn_towards(double yaw, double target, double max_step) {
		return wrap_angle(yaw + std::clamp(wrap_angle(target - yaw), -max_step, max_step));
	}

	/// Unbounded: altitude limits are the global planner's job.
	ContinuousSearchSpace<M> free_space(double margin) const {
		const Eigen::AlignedBox3d everywhere(Eigen::Vector3d::Constant(-1e6), Eigen::Vector3d::Constant(1e6));
		return ContinuousSearchSpace<M>(this->m_map.map(), everywhere, margin, m_config.unknown_is_free);
	}

	bool can_request_from(const Eigen::Vector3d& position) const { return free_space(m_config.global_margin).is_free(position); }

	/// The line is checked without a margin: the drone is already inside it.
	bool escape_free(const Eigen::Vector3d& from, const Eigen::Vector3d& to) const {
		return can_request_from(to) && free_space(0.0).segment_free(from, to);
	}

	std::optional<Eigen::Vector3d> find_escape_point(const Eigen::Vector3d& position) const {
		for (const Eigen::Vector3d& offset : m_escape_offsets) {
			if (escape_free(position, position + offset)) return position + offset;
		}
		return std::nullopt;
	}

	TrajectoryLocalPlannerConfig m_config;
	Topic<TrajectoryPlannerReport>* m_reports;
	TrajectoryPlannerReport m_report;
	std::size_t m_point_count = 0;
	std::vector<Eigen::Vector3d> m_escape_offsets;  ///< nearest first: find_escape_point() takes the first that works

	TrajectoryPlannerState m_state = TrajectoryPlannerState::Waiting;
	ReplanReason m_reason = ReplanReason::NoPath;
	TimeSec m_request_after = kNever;
	bool m_route_checked = false;  ///< the current route was found blocked or free at least once

	SmoothedPath m_path;
	std::vector<double> m_path_limit;  ///< from slope and curvature
	std::vector<MotionState> m_plan;  ///< the last plan, continued in the next cycle; read only while Following

	VelocityEstimator m_velocity;

	std::optional<Setpoint> m_hold;
	std::optional<double> m_yaw;  ///< of the last trajectory; the drone's at first
	std::optional<Eigen::Vector3d> m_escape_target;
};

}
