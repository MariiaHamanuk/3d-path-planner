#pragma once

// One flight of the whole system (mapper, global and local planner) through a Scene, in sim-time
// lockstep on one thread, for the synthetic benchmark.

#include "counting_map.hpp"
#include "scenes.hpp"
#include "synthetic_camera.hpp"

#include "core/communication.hpp"
#include "mapping/esdf_grid_map.hpp"
#include "mapping/mapper.hpp"
#include "pipeline/clients.hpp"
#include "pipeline/factories.hpp"
#include "planning/local/trajectory_local_planner.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace path3d {

/// Settings of a synthetic flight.
struct FlightConfig {
	SearchPlannerConfig global;           ///< max_altitude is taken from the scene
	TrajectoryLocalPlannerConfig local;
	SyntheticCameraConfig camera;
	TimeSec cycle = 0.1;                  ///< sim time of one cycle: a depth frame, a mapper update and a local planner cycle
	TimeSec time_limit = 300.0;           ///< the flight ends here if the drone has not arrived, s of sim time
	int check_samples = 200000;           ///< clearance checks timed on the final map for check_ns
};

/// What one flight did and how long each part computed (wall time; planners and mapper only).
struct FlightResult {
	// Outcome (ground truth from the scene, not from the map)
	bool arrived = false;
	double flight_time_s = 0.0;    ///< sim time until arrival or the limit
	double flown_length_m = 0.0;
	double climb_m = 0.0;          ///< sum of the upward parts of the flown path
	double min_clearance_m = 0.0;  ///< closest the drone came to an obstacle
	int collisions = 0;            ///< cycles whose flown segment entered an obstacle

	// Global planner
	int plans = 0;
	int failed_plans = 0;
	double plan_median_ms = 0.0;
	double plan_max_ms = 0.0;
	double plan_total_ms = 0.0;
	double first_path_length_m = 0.0;  ///< of the first path found
	double waypoints = 0.0;            ///< of the first path found

	// Local planner
	int cycles = 0;
	double cycle_median_ms = 0.0;
	double cycle_p95_ms = 0.0;
	double cycle_max_ms = 0.0;
	double local_total_ms = 0.0;

	// Mapping
	double integrate_median_ms = 0.0;  ///< one depth frame into the map
	double update_median_ms = 0.0;     ///< one update for the planners (for the ESDF: the distance fields too)
	double mapping_total_ms = 0.0;
	std::size_t known_voxels = 0;
	std::size_t distance_voxels = 0;   ///< voxels with stored distances (ESDF only)

	// Clearance checks of both planners
	std::size_t checks = 0;
	double check_ns = 0.0;             ///< one check on the final map, at the global planner's margin
	double check_total_ms = 0.0;       ///< estimate: checks * check_ns

	double compute_total_ms = 0.0;     ///< mapping + global + local

	std::vector<Eigen::Vector3d> flown;  ///< the drone's position after every cycle, from the start
};

namespace detail {

inline double elapsed_ms(std::chrono::steady_clock::time_point begin) {
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
}

/// The value below which `fraction` of `values` lie (0.5: the median).
inline double quantile(std::vector<double> values, double fraction) {
	if (values.empty()) return 0.0;
	const auto at = values.begin() + static_cast<std::ptrdiff_t>(fraction * static_cast<double>(values.size() - 1) + 0.5);
	std::nth_element(values.begin(), at, values.end());
	return *at;
}

inline double polyline_length(const std::vector<Eigen::Vector3d>& points) {
	double length = 0.0;
	for (std::size_t i = 1; i < points.size(); ++i) length += (points[i] - points[i - 1]).norm();
	return length;
}

inline StampedPose pose_at(const Eigen::Vector3d& position, double yaw, TimeSec stamp) {
	StampedPose pose;
	pose.stamp = stamp;
	pose.pose.position = position;
	pose.pose.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
	return pose;
}

/// Nanoseconds per clearance check on `map` at `radius_voxels`, around random points of `box`.
template <class M>
double time_checks(const M& map, const Eigen::AlignedBox3d& box, int radius_voxels, int samples) {
	if (samples <= 0) return 0.0;
	std::mt19937 rng(7);
	std::vector<Eigen::Vector3i> indices;
	indices.reserve(static_cast<std::size_t>(samples));
	std::uniform_real_distribution<double> unit(0.0, 1.0);
	for (int i = 0; i < samples; ++i) {
		const Eigen::Vector3d p = box.min() + (box.max() - box.min()).cwiseProduct(Eigen::Vector3d(unit(rng), unit(rng), unit(rng)));
		indices.push_back(map.index_of(p));
	}
	std::size_t free = 0;
	const auto begin = std::chrono::steady_clock::now();
	for (const Eigen::Vector3i& index : indices) free += ball_occupancy_at(map, index, radius_voxels) == Occupancy::Free;
	const double ms = elapsed_ms(begin);
	/// keep the loop from being optimized away
	volatile std::size_t sink = free;
	(void)sink;
	return ms * 1e6 / samples;
}

}

/**
 * @brief Flies the drone from the start of `scene` to its goal with the whole system on map M.
 *
 * Every cycle: the camera renders a depth frame at the drone; `mapper` integrates it and makes an
 * update (the first one a keyframe), which both planners' map copies read; the local planner plans
 * one cycle; a request it makes is answered by the global planner (`planner_name`, see
 * init::named_global_planner) and reaches it the next cycle. The drone flies the trajectory
 * perfectly. Only the mapper and planner calls are timed.
 */
template <ReplicatedMap M>
FlightResult fly(const Scene& scene, Mapper<M>& mapper, const std::string& planner_name, FlightConfig config) {
	using Counted = CountingMap<M>;
	config.global.max_altitude = scene.max_altitude;

	Topic<typename M::Update> updates;
	Topic<StampedPose> poses;
	MapClient<Counted> global_map(updates);
	MapClient<Counted> local_map(updates);
	UavClient global_uav(poses);
	UavClient local_uav(poses);
	const auto global = init::named_global_planner(planner_name, config.global)(global_map, global_uav, scene.goal);
	TrajectoryLocalPlanner<Counted> local(local_map, local_uav, config.local);
	const SyntheticCamera camera(config.camera);
	Counted::reset_checks();

	FlightResult result;
	result.min_clearance_m = clearance(scene, scene.start);
	std::vector<double> plan_ms;
	std::vector<double> cycle_ms;
	std::vector<double> integrate_ms;
	std::vector<double> update_ms;
	std::vector<Eigen::Vector3d>& flown = result.flown;
	flown.push_back(scene.start);

	Eigen::Vector3d position = scene.start;
	double yaw = 0.0;
	TimeSec stamp = 0.0;
	std::uint64_t last_id = 0;
	std::optional<GlobalPath> answer;
	std::optional<Trajectory> trajectory;
	for (bool first = true; stamp < config.time_limit && local.state() != TrajectoryPlannerState::Arrived; first = false) {
		const StampedPose pose = detail::pose_at(position, yaw, stamp);
		const SensorFrame frame = camera.render(scene, pose);

		auto begin = std::chrono::steady_clock::now();
		mapper.integrate(frame);
		integrate_ms.push_back(detail::elapsed_ms(begin));
		begin = std::chrono::steady_clock::now();
		std::optional<typename M::Update> update = mapper.make_update(first);
		update_ms.push_back(detail::elapsed_ms(begin));
		if (update) updates.publish(std::move(*update));

		poses.publish(pose);
		if (local.prepare()) {
			begin = std::chrono::steady_clock::now();
			LocalStep step = local.plan(answer ? &*answer : nullptr);
			cycle_ms.push_back(detail::elapsed_ms(begin));
			answer.reset();
			if (step.trajectory) trajectory = std::move(step.trajectory);
			if (step.request && global->prepare()) {
				step.request->id = ++last_id;
				begin = std::chrono::steady_clock::now();
				answer = global->plan(*step.request);
				plan_ms.push_back(detail::elapsed_ms(begin));
				answer->request_id = last_id;
				const bool found = answer->status == PlanStatus::Ok && answer->waypoints.size() >= 2;
				if (!found) ++result.failed_plans;
				if (found && result.first_path_length_m == 0.0) {
					result.first_path_length_m = detail::polyline_length(answer->waypoints);
					result.waypoints = static_cast<double>(answer->waypoints.size());
				}
			}
		}

		/// the drone flies the newest trajectory perfectly for one cycle
		stamp += config.cycle;
		if (trajectory) {
			if (const std::optional<Setpoint> next = trajectory->sample(stamp)) {
				const Eigen::Vector3d from = position;
				position = next->position;
				yaw = next->yaw;
				bool collided = false;
				for (int i = 1; i <= 5; ++i) {
					const double distance = clearance(scene, from + (position - from) * (i / 5.0));
					result.min_clearance_m = std::min(result.min_clearance_m, distance);
					collided |= distance < 0.0;
				}
				result.collisions += collided;
				result.climb_m += std::max(0.0, position.z() - from.z());
				flown.push_back(position);
			}
		}
	}

	result.arrived = local.state() == TrajectoryPlannerState::Arrived;
	result.flight_time_s = stamp;
	result.flown_length_m = detail::polyline_length(flown);

	result.plans = static_cast<int>(plan_ms.size());
	result.plan_median_ms = detail::quantile(plan_ms, 0.5);
	result.plan_max_ms = plan_ms.empty() ? 0.0 : *std::max_element(plan_ms.begin(), plan_ms.end());
	for (const double ms : plan_ms) result.plan_total_ms += ms;

	result.cycles = static_cast<int>(cycle_ms.size());
	result.cycle_median_ms = detail::quantile(cycle_ms, 0.5);
	result.cycle_p95_ms = detail::quantile(cycle_ms, 0.95);
	result.cycle_max_ms = cycle_ms.empty() ? 0.0 : *std::max_element(cycle_ms.begin(), cycle_ms.end());
	for (const double ms : cycle_ms) result.local_total_ms += ms;

	result.integrate_median_ms = detail::quantile(integrate_ms, 0.5);
	result.update_median_ms = detail::quantile(update_ms, 0.5);
	for (const double ms : integrate_ms) result.mapping_total_ms += ms;
	for (const double ms : update_ms) result.mapping_total_ms += ms;

	local.prepare();
	const M& map = local_map.map().as_map();
	if constexpr (std::same_as<M, EsdfGridMap>) {
		result.known_voxels = map.occupancy_grid().known_count();
		result.distance_voxels = map.distances().size();
	} else {
		result.known_voxels = map.known_count();
	}

	result.checks = Counted::checks();
	const int radius_voxels = static_cast<int>(std::ceil(config.global.margin / map.resolution()));
	Eigen::AlignedBox3d box(scene.start);
	box.extend(scene.goal);
	box.min() -= Eigen::Vector3d(config.global.padding, config.global.padding, 0.0);
	box.max() += Eigen::Vector3d(config.global.padding, config.global.padding, 0.0);
	box.min().z() = config.global.min_altitude;
	box.max().z() = scene.max_altitude;
	result.check_ns = detail::time_checks(map, box, radius_voxels, config.check_samples);
	result.check_total_ms = static_cast<double>(result.checks) * result.check_ns * 1e-6;

	result.compute_total_ms = result.mapping_total_ms + result.plan_total_ms + result.local_total_ms;
	return result;
}

}
