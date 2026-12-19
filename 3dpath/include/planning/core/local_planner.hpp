#pragma once

#include "pipeline/clients.hpp"
#include "mapping/map_view.hpp"

#include <optional>

namespace path3d {

/**
 * @brief Output of one local planning cycle.
 */
struct LocalStep {
	std::optional<ReplanRequest> request;  ///< replan request for the global planner, if needed
	std::optional<Trajectory> trajectory;  ///< new trajectory for the drone; empty keeps the last one
};

/**
 * @brief Turns global paths into short trajectories, one control cycle at a time, on its own copy
 * of the map. Use message stamps (sim time) for every time step, never the clock or the cycle rate.
 */
template <ReplicatedMap M>
class LocalPlanner {
public:
	virtual ~LocalPlanner() = default;
	LocalPlanner(const LocalPlanner&) = delete;
	LocalPlanner& operator=(const LocalPlanner&) = delete;

	/// Updates the map copy before each cycle; true once a map and a pose exist.
	bool prepare() {
		const bool map_ready = m_map.sync();
		return map_ready && m_uav.pose().has_value();
	}

	/// One cycle. `new_route` is a route that arrived since the last cycle, or null. Return a
	/// trajectory every cycle (the commander holds position once it is too old), and keep returning
	/// the request while it is needed: the thread drops repeats while one is unanswered.
	virtual LocalStep plan(const GlobalPath* new_route) = 0;

protected:
	LocalPlanner(MapClient<M>& map, UavClient& uav) : m_map(map), m_uav(uav) {}

	MapClient<M>& m_map;
	UavClient& m_uav;
};

}
