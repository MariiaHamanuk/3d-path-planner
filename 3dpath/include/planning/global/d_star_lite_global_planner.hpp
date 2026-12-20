#pragma once

#include "mapping/map_view.hpp"
#include "pipeline/clients.hpp"
#include "planning/core/global_planner.hpp"
#include "planning/costs/length_cost.hpp"
#include "planning/costs/move_cost.hpp"
#include "planning/global/algorithms/d_star_lite.hpp"
#include "planning/global/algorithms/heuristics.hpp"
#include "planning/global/search_planner_common.hpp"
#include "planning/search_spaces/grid_map_search_space.hpp"
#include "profiling/scoped_timer.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <unordered_set>
#include <utility>
#include <vector>

namespace path3d {

/**
 * @brief What a change of a voxel from one Occupancy to another does to the paths in a search
 * space, worked out once for the 9 pairs (a search repairs thousands of changes per plan).
 */
template <GridMap M, MoveCost Cost>
class ChangeEffects {
public:
	explicit ChangeEffects(const GridMapSearchSpace<M, Cost>& space) {
		constexpr std::array<Occupancy, 3> kAll = {Occupancy::Free, Occupancy::Occupied, Occupancy::Unknown};
		for (const Occupancy before : kAll) {
			for (const Occupancy after : kAll) {
				Effect& effect = m_effects[index(before)][index(after)];
				effect.matters = space.passable(before) != space.passable(after);
				effect.can_lower = space.passable(after) && !space.passable(before);
				for (const GridStep& step : grid_steps()) {
					const double old_cost = space.cost()(Eigen::Vector3i::Zero(), step.offset, before);
					const double new_cost = space.cost()(Eigen::Vector3i::Zero(), step.offset, after);
					effect.matters = effect.matters || old_cost != new_cost;
					effect.can_lower = effect.can_lower || new_cost < old_cost;
				}
			}
		}
	}

	/// Whether the change can change a path at all: it flips the voxel between passable and not, or
	/// changes what a step into it costs. With Unknown passable at the cost of Free (the default),
	/// only a voxel that becomes or stops being Occupied matters: the free space the camera clears
	/// while flying does not.
	bool matters(const VoxelChange& change) const { return effect(change).matters; }

	/// Whether the change can make a way cheaper (a voxel opens, or a step into it gets cheaper),
	/// and so give a way to a node the search does not hold yet.
	bool can_lower(const VoxelChange& change) const { return effect(change).can_lower; }

private:
	struct Effect {
		bool matters = false;
		bool can_lower = false;
	};

	static std::size_t index(Occupancy occupancy) { return static_cast<std::size_t>(occupancy); }
	const Effect& effect(const VoxelChange& change) const { return m_effects[index(change.before)][index(change.after)]; }

	std::array<std::array<Effect, 3>, 3> m_effects{};
};

/**
 * @brief The first half of repairing `search` after the map under `space` changed by `changes`:
 * forgets what `space` cached about the voxels within the margin of a changed voxel, and returns
 * the nodes whose steps out may cost something else now (those within one step more). Changes
 * that cannot change a path are skipped (ChangeEffects::matters()); of a change that can only make
 * steps dearer, only the nodes the search holds are returned, because a node it does not hold has
 * no way to the goal to lose. The second half is DStarLite::update_node() for each node (see
 * repair()); in between, the caller can decide that starting over is cheaper.
 */
template <GridMap M, MoveCost Cost, SearchHeuristic H>
std::unordered_set<Eigen::Vector3i, VoxelHash> forget_changed(GridMapSearchSpace<M, Cost>& space, const DStarLite<GridMapSearchSpace<M, Cost>, H>& search,
                                                              const std::vector<VoxelChange>& changes) {
	const ChangeEffects<M, Cost> effects(space);
	std::unordered_set<Eigen::Vector3i, VoxelHash> affected;
	const int margin = space.margin_voxels();
	const int reach = margin + 1;
	for (const VoxelChange& change : changes) {
		if (!effects.matters(change)) continue;
		const bool can_lower = effects.can_lower(change);
		for (int dx = -reach; dx <= reach; ++dx) {
			for (int dy = -reach; dy <= reach; ++dy) {
				for (int dz = -reach; dz <= reach; ++dz) {
					const Eigen::Vector3i node = change.index + Eigen::Vector3i(dx, dy, dz);
					if (!space.contains(node)) continue;
					if (std::abs(dx) <= margin && std::abs(dy) <= margin && std::abs(dz) <= margin) space.forget(node);
					if (can_lower || search.knows(node)) affected.insert(node);
				}
			}
		}
	}
	return affected;
}

/// Repairs `search` after the map under `space` changed by `changes` (forget_changed(), then
/// update_node() for every node it returns). Returns how many nodes it recomputed.
template <GridMap M, MoveCost Cost, SearchHeuristic H>
std::size_t repair(GridMapSearchSpace<M, Cost>& space, DStarLite<GridMapSearchSpace<M, Cost>, H>& search, const std::vector<VoxelChange>& changes) {
	const auto affected = forget_changed(space, search, changes);
	/// every cached voxel is fresh before any node is recomputed
	for (const Eigen::Vector3i& node : affected) search.update_node(node);
	return affected.size();
}

/**
 * @brief Settings of DStarLiteGlobalPlanner on top of SearchPlannerConfig.
 */
struct DStarLiteConfig {
	/// m around the drone and the goal of the first plan: the search box, which then stays fixed (a
	/// search cannot keep its costs when its graph changes). Wider than for A*: the search only
	/// stores the voxels it reaches, so the box costs nothing until it is needed, and a drone that
	/// leaves it makes the search start over. The price: with no path at all, the search goes
	/// through the whole box before it says so (or stops at max_expansions).
	double padding = 20.0;
	/// A change that makes the search recompute more nodes than this share of the ones it holds
	/// starts it over instead: a repair that touches most of the search is no cheaper.
	double restart_share = 0.5;
	/// A search that holds more nodes than this starts over (memory).
	std::size_t max_nodes = 4'000'000;
};

/**
 * @brief Global planner that runs D* Lite on the voxels of a GridMap, from the drone to a fixed
 * goal. The first plan costs about what A* costs (it is a search backwards, from the goal); every
 * plan after that repairs the last one: the costs to the goal stay valid while the drone flies,
 * and a map change is spread only as far as it changes them. The paths are the same as
 * AStarGlobalPlanner's (shortest on the grid of 26 neighbors), and become waypoints the same way.
 *
 * It learns what changed from its MapClient's journal (track_changes()), and keeps its search box
 * fixed (DStarLiteConfig::padding around the drone and the goal of the first plan). It starts
 * over when the drone leaves the box, when the map's resolution changes, when a change would
 * touch most of the search, or when the search grows too big.
 *
 * @tparam M Map type; a GridMap that can be replicated and reports its changes (LogOddsGridMap).
 * @tparam H Heuristic on voxel indices; must be consistent for `Cost` (OctileHeuristic is, for
 *   LengthCost with unknown_cost >= 1 and climb_cost >= 0).
 * @tparam Cost What a move between two voxels costs (see MoveCost).
 */
template <class M, class H = OctileHeuristic, class Cost = LengthCost>
    requires ChangeReportingMap<M> && SearchHeuristic<H> && MoveCost<Cost>
class DStarLiteGlobalPlanner : public GlobalPlanner<M> {
public:
	using Space = GridMapSearchSpace<M, Cost>;
	using Search = DStarLite<Space, H>;

	/**
	 * @param map The planner's copy of the map; its change journal is turned on here.
	 * @param uav Access to the drone pose.
	 * @param goal Where every path ends.
	 * @param config Margin, unknown space, altitude limits, start snap, max expansions (its padding
	 *   is not used: see `d_star_lite`).
	 * @param d_star_lite The search box and when to start over.
	 */
	DStarLiteGlobalPlanner(MapClient<M>& map, UavClient& uav, Eigen::Vector3d goal, SearchPlannerConfig config = {},
	                       DStarLiteConfig d_star_lite = {}, H heuristic = {}, Cost cost = {})
	    : GlobalPlanner<M>(map, uav),
	      m_config(config),
	      m_d_star_lite(d_star_lite),
	      m_heuristic(std::move(heuristic)),
	      m_cost(std::move(cost)),
	      m_goal(std::move(goal)) {
		map.track_changes();
	}

	GlobalPath plan(const ReplanRequest& request) override {
		profiling::ScopedTime timer("global_planner::dstar");
		const M& map = this->m_map.map();
		GlobalPath path;
		path.stamp = map.stamp;

		/// first the search catches up with the map (also when this plan fails: it must stay valid)
		const std::vector<VoxelChange> changes = this->m_map.take_changes();
		if (!m_search || map.resolution() != m_resolution || !m_space->contains(map.index_of(request.position)) ||
		    m_search->node_count() > m_d_star_lite.max_nodes) {
			start_over(request.position);
		} else if (!changes.empty()) {
			const auto affected = forget_changed(*m_space, *m_search, changes);
			if (static_cast<double>(affected.size()) > m_d_star_lite.restart_share * static_cast<double>(m_search->node_count())) {
				start_over(request.position);
			} else {
				for (const Eigen::Vector3i& node : affected) m_search->update_node(node);
			}
		}

		const auto start = reachable_start(map, request.position, m_config.start_snap, map.resolution(), m_config.unknown_is_free,
		                                   [&](const Eigen::Vector3d& p) { return m_space->is_free(map.index_of(p)); });
		if (!start) {
			path.status = PlanStatus::Failed;
			return path;
		}
		m_search->move_start(map.index_of(*start));
		const SearchResult result = m_search->plan(m_config.max_expansions);
		if (!result.found()) {
			path.status = PlanStatus::Failed;
			return path;
		}
		path.waypoints = voxel_path_waypoints(map, result.path, *start, m_goal);
		if (*start != request.position) path.waypoints.insert(path.waypoints.begin(), request.position);
		return path;
	}

	/// How often the search started over (the first plan included).
	std::size_t restart_count() const { return m_restart_count; }

private:
	/// A new search, in the box around `position` and the goal.
	void start_over(const Eigen::Vector3d& position) {
		const M& map = this->m_map.map();
		const Eigen::AlignedBox3d box = search_bounds(position, m_goal, m_d_star_lite.padding, m_config.min_altitude, m_config.max_altitude);
		m_search.reset();
		m_space = std::make_unique<Space>(map, box, m_config.margin, m_config.unknown_is_free, m_cost);
		m_search = std::make_unique<Search>(*m_space, map.index_of(m_goal), m_heuristic);
		m_resolution = map.resolution();
		++m_restart_count;
	}

	SearchPlannerConfig m_config;
	DStarLiteConfig m_d_star_lite;
	H m_heuristic;
	Cost m_cost;
	Eigen::Vector3d m_goal;
	std::unique_ptr<Space> m_space;   ///< the graph the search keeps; before m_search, which refers to it
	std::unique_ptr<Search> m_search;
	double m_resolution = 0.0;        ///< of the map m_space was made for
	std::size_t m_restart_count = 0;
};

}
