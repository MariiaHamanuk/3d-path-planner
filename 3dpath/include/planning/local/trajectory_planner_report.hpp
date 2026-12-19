#pragma once

#include "core/types.hpp"

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

namespace path3d {

/// What the TrajectoryLocalPlanner is doing.
enum class TrajectoryPlannerState {
	Waiting,    ///< hovers and asks for a route, after `replan_backoff` if the last one was useless
	Following,  ///< flies the route; brakes and asks for a new one when it is blocked
	Escaping,   ///< moves out of the margin of an obstacle, so that a new route can start here
	Arrived,    ///< hovers at the end of the route
};

inline const char* to_string(TrajectoryPlannerState state) {
	switch (state) {
		case TrajectoryPlannerState::Waiting:
			return "waiting";
		case TrajectoryPlannerState::Following:
			return "following";
		case TrajectoryPlannerState::Escaping:
			return "escaping";
		case TrajectoryPlannerState::Arrived:
			return "arrived";
	}
	return "unknown";
}

/**
 * @brief What one cycle of the TrajectoryLocalPlanner saw and decided, for logs and visualization.
 * In m, s (sim time), rad; distances are along the path from the planned point.
 */
struct TrajectoryPlannerReport {
	static constexpr double kNone = std::numeric_limits<double>::infinity();

	TimeSec stamp = 0.0;  ///< pose stamp of the cycle
	TrajectoryPlannerState state = TrajectoryPlannerState::Waiting;  ///< after the cycle
	Eigen::Vector3d position = Eigen::Vector3d::Zero();
	Eigen::Vector3d velocity = Eigen::Vector3d::Zero();         ///< commanded
	Eigen::Vector3d actual_velocity = Eigen::Vector3d::Zero();  ///< measured
	double yaw_error = 0.0;       ///< between where the camera looks and where the drone moves
	double tracking_error = 0.0;  ///< drone to its planned point
	bool resynced = false;        ///< the plan restarted from the real drone
	TimeSec map_age = 0.0;        ///< pose stamp - map stamp
	double clearance = kNone;     ///< to the surface of the nearest occupied voxel, within the planner's kClearanceRadius; kNone beyond

	std::optional<PlanStatus> route;     ///< a global answer arrived in this cycle
	std::uint64_t route_request_id = 0;  ///< the request it answers
	std::size_t route_waypoints = 0;

	bool blocked = false;              ///< the path ahead runs into the margin of an obstacle
	double margin_distance = kNone;    ///< to the first point of the path inside the margin
	double obstacle_distance = kNone;  ///< to the first point of the path in an occupied voxel
	double braking_distance = 0.0;     ///< at max_acceleration
	bool emergency = false;            ///< braking harder than max_acceleration
	std::optional<Eigen::Vector3d> stop_point;  ///< where the plan stops, while blocked

	std::shared_ptr<const std::vector<Eigen::Vector3d>> path;  ///< the smoothed path, shared
};

}
