#pragma once

/// Factories for Pipeline's components (see Pipeline::Factories) in the common cases. A component
/// with an unusual constructor gets its own lambda in the app instead. The reader and vehicle
/// factories live with their classes (io/sim_reader.hpp, io/mavsdk_vehicle.hpp).

#include "mapping/esdf_mapper.hpp"
#include "mapping/log_odds_mapper.hpp"
#include "pipeline/pipeline.hpp"
#include "planning/local/trajectory_local_planner.hpp"

#include <Eigen/Core>

#include <concepts>
#include <memory>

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
	return [args...]<class M>(MapClient<M>& map, UavClient& uav, const Eigen::Vector3d& goal) -> std::unique_ptr<GlobalPlanner<M, ReplanRequest, GlobalPath>>
	           requires std::derived_from<P, GlobalPlanner<M, ReplanRequest, GlobalPath>> &&
	                    std::constructible_from<P, MapClient<M>&, UavClient&, const Eigen::Vector3d&, const Args&...>
	{ return std::make_unique<P>(map, uav, goal, args...); };
}

/// Local planner P, built as P(map, uav, args...).
template <class P, std::copy_constructible... Args>
auto local_planner(Args... args) {
	return [args...]<class M>(MapClient<M>& map, UavClient& uav) -> std::unique_ptr<LocalPlanner<M, GlobalPath, ReplanRequest>>
	           requires std::derived_from<P, LocalPlanner<M, GlobalPath, ReplanRequest>> && std::constructible_from<P, MapClient<M>&, UavClient&, const Args&...>
	{ return std::make_unique<P>(map, uav, args...); };
}

/// TrajectoryLocalPlanner, publishing its reports into `reports` (which must outlive the Pipeline).
inline auto trajectory_local_planner(TrajectoryLocalPlannerConfig config, Topic<TrajectoryPlannerReport>& reports) {
	return [config, &reports]<class M>(MapClient<M>& map, UavClient& uav)
	           -> std::unique_ptr<LocalPlanner<M, GlobalPath, ReplanRequest>> { return std::make_unique<TrajectoryLocalPlanner<M>>(map, uav, config, &reports); };
}

}
