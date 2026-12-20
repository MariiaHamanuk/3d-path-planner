#pragma once

/// Factories for Pipeline's components (see Pipeline::Factories) in the common cases. A component
/// with an unusual constructor gets its own lambda in the app instead. The reader and vehicle
/// factories live with their classes (io/sim_reader.hpp, io/mavsdk_vehicle.hpp).

#include "mapping/esdf_mapper.hpp"
#include "mapping/log_odds_mapper.hpp"
#include "pipeline/pipeline.hpp"
#include "planning/global/d_star_lite_global_planner.hpp"
#include "planning/global/grid_global_planners.hpp"
#include "planning/global/sampling_global_planners.hpp"
#include "planning/local/trajectory_local_planner.hpp"

#include <Eigen/Core>

#include <array>
#include <concepts>
#include <memory>
#include <string>
#include <string_view>

namespace path3d::init {

inline auto log_odds_mapper(LogOddsMapperConfig config) {
	return [config]() -> std::unique_ptr<Mapper<LogOddsGridMap>> { return std::make_unique<LogOddsMapper>(config); };
}

inline auto esdf_mapper(EsdfMapperConfig config) {
	return [config]() -> std::unique_ptr<Mapper<EsdfGridMap>> { return std::make_unique<EsdfMapper>(config); };
}

/// Global planner P, built as P(map, uav, goal, args...).
template <class P, std::copy_constructible... Args>
auto global_planner(Args... args) {
	return [args...]<class M>(MapClient<M>& map, UavClient& uav, const Eigen::Vector3d& goal) -> std::unique_ptr<GlobalPlanner<M>>
	           requires std::derived_from<P, GlobalPlanner<M>> &&
	                    std::constructible_from<P, MapClient<M>&, UavClient&, const Eigen::Vector3d&, const Args&...>
	{ return std::make_unique<P>(map, uav, goal, args...); };
}

/// Local planner P, built as P(map, uav, args...).
template <class P, std::copy_constructible... Args>
auto local_planner(Args... args) {
	return [args...]<class M>(MapClient<M>& map, UavClient& uav) -> std::unique_ptr<LocalPlanner<M>>
	           requires std::derived_from<P, LocalPlanner<M>> && std::constructible_from<P, MapClient<M>&, UavClient&, const Args&...>
	{ return std::make_unique<P>(map, uav, args...); };
}

/// TrajectoryLocalPlanner, publishing its reports into `reports` (which must outlive the Pipeline).
inline auto trajectory_local_planner(TrajectoryLocalPlannerConfig config, Topic<TrajectoryPlannerReport>& reports) {
	return [config, &reports]<class M>(MapClient<M>& map, UavClient& uav)
	           -> std::unique_ptr<LocalPlanner<M>> { return std::make_unique<TrajectoryLocalPlanner<M>>(map, uav, config, &reports); };
}

/// The names named_global_planner() knows.
inline constexpr std::array<std::string_view, 7> kGlobalPlannerNames = {"astar", "theta", "dijkstra", "dstar", "rrt", "rrt_star", "rrt_connect"};

/// A global planner factory for every map: the planner class is picked by `name` (one of
/// kGlobalPlannerNames; another name gives RRT-Connect), the map type by the Pipeline it goes to.
inline auto named_global_planner(std::string name, SearchPlannerConfig config) {
	return [name = std::move(name), config]<class M>(MapClient<M>& map, UavClient& uav, const Eigen::Vector3d& goal) -> std::unique_ptr<GlobalPlanner<M>> {
		if (name == "astar") return std::make_unique<AStarGlobalPlanner<M>>(map, uav, goal, config);
		if (name == "theta") return std::make_unique<LazyThetaStarGlobalPlanner<M>>(map, uav, goal, config);
		if (name == "dijkstra") return std::make_unique<AStarGlobalPlanner<M, ZeroHeuristic>>(map, uav, goal, config);
		if (name == "dstar") return std::make_unique<DStarLiteGlobalPlanner<M>>(map, uav, goal, config);
		if (name == "rrt") return std::make_unique<RrtGlobalPlanner<M>>(map, uav, goal, config);
		if (name == "rrt_star") return std::make_unique<RrtStarGlobalPlanner<M>>(map, uav, goal, config);
		return std::make_unique<RrtConnectGlobalPlanner<M>>(map, uav, goal, config);
	};
}

}
