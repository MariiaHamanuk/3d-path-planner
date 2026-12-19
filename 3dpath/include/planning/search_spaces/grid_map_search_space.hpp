#pragma once

#include "mapping/map_view.hpp"
#include "planning/search_spaces/passability.hpp"
#include "planning/costs/length_cost.hpp"
#include "planning/costs/move_cost.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <unordered_map>

namespace path3d {

/// A step to a neighboring voxel and its length in voxels (1, sqrt(2) or sqrt(3)). Which voxels
/// count as neighbors is the search's choice: GridMapSearchSpace uses the 26 around a voxel.
struct GridStep {
	Eigen::Vector3i offset;
	double length;
};

/// The 26 steps from a voxel to the voxels around it.
inline const std::array<GridStep, 26>& grid_steps() {
	static const std::array<GridStep, 26> steps = [] {
		std::array<GridStep, 26> result{};
		std::size_t count = 0;
		for (int dx = -1; dx <= 1; ++dx) {
			for (int dy = -1; dy <= 1; ++dy) {
				for (int dz = -1; dz <= 1; ++dz) {
					if (dx == 0 && dy == 0 && dz == 0) continue;
					result[count++] = {Eigen::Vector3i(dx, dy, dz), std::sqrt(static_cast<double>(dx * dx + dy * dy + dz * dz))};
				}
			}
		}
		return result;
	}();
	return steps;
}

/**
 * @brief A GridMap seen as a graph for a_star(): a node is a voxel index, its neighbors are the 26
 * voxels around it. What a step costs is up to `Cost` (a MoveCost; LengthCost by default).
 *
 * The price of a straight line between two voxels, which lazy_theta_star() needs, is GridLineOfSightCost.
 *
 * Only voxels inside `bounds` are nodes, so a search on an unbounded map ends. The free test of
 * a voxel checks a ball of `margin` around it and is cached (with the voxel's occupancy, which
 * prices a step into it), because A* asks about the same voxel from each of its neighbors. Keep the graph for one search only: it holds a reference to the map,
 * and the cache would go stale when the map changes. An incremental search that keeps it across
 * map changes (d_star_lite()) must forget() the voxels whose free test the change may have changed.
 */
template <GridMap M, MoveCost Cost = LengthCost>
class GridMapSearchSpace {
public:
	GridMapSearchSpace(const M& map, const Eigen::AlignedBox3d& bounds, double margin, bool unknown_is_free, Cost cost = {})
	    : m_map(map),
	      m_lower(map.index_of(bounds.min())),
	      m_upper(map.index_of(bounds.max())),
	      m_margin_voxels(static_cast<int>(std::ceil(margin / map.resolution()))),
	      m_unknown_is_free(unknown_is_free),
	      m_cost(std::move(cost)) {}

	bool is_free(const Eigen::Vector3i& node) const {
		if (!contains(node)) return false;
		return voxel(node).free;
	}

	template <class Visit>
	void for_each_neighbor(const Eigen::Vector3i& node, Visit&& visit) const {
		for (const GridStep& step : grid_steps()) {
			const Eigen::Vector3i neighbor = node + step.offset;
			if (!contains(neighbor)) continue;
			const Voxel& v = voxel(neighbor);
			if (!v.free) continue;
			visit(neighbor, m_cost(node, neighbor, v.occupancy));
		}
	}

	/// What the step from `from` to its neighbor `to` costs; infinity when either is not free. The
	/// cost of a step may depend on its direction (climbing), so an incremental search, which also
	/// needs the steps into a voxel, asks for them here.
	double step_cost(const Eigen::Vector3i& from, const Eigen::Vector3i& to) const {
		if (!is_free(from) || !is_free(to)) return std::numeric_limits<double>::infinity();
		return m_cost(from, to, voxel(to).occupancy);
	}

	/// Drops what is cached about the voxel at `index`: the next query looks at the map again.
	void forget(const Eigen::Vector3i& index) { m_voxels.erase(index); }

	/// Whether the voxel at `index` lies inside the bounds (whether it can be a node at all).
	bool contains(const Eigen::Vector3i& index) const {
		return (index.array() >= m_lower.array()).all() && (index.array() <= m_upper.array()).all();
	}

	/// Radius of the ball the free test checks, voxels: a change of one voxel can change the free
	/// test of the voxels this close to it.
	int margin_voxels() const { return m_margin_voxels; }

	/// Whether a voxel of this occupancy may be flown through, as this space sees Unknown.
	bool passable(Occupancy occupancy) const { return is_passable(occupancy, m_unknown_is_free); }

	const M& map() const { return m_map; }
	const Cost& cost() const { return m_cost; }

private:
	/// What is cached about a voxel: its free test, and its occupancy (what a step into it costs).
	struct Voxel {
		bool free;
		Occupancy occupancy;
	};

	/// The cached facts of a voxel inside the bounds, looked up in the map on first use.
	const Voxel& voxel(const Eigen::Vector3i& node) const {
		const auto cached = m_voxels.find(node);
		if (cached != m_voxels.end()) return cached->second;
		return m_voxels.emplace(node, Voxel{is_clear_at(m_map, node, m_margin_voxels, m_unknown_is_free), m_map.occupancy_at(node)}).first->second;
	}

	const M& m_map;
	Eigen::Vector3i m_lower;
	Eigen::Vector3i m_upper;
	int m_margin_voxels;
	bool m_unknown_is_free;
	Cost m_cost;
	mutable std::unordered_map<Eigen::Vector3i, Voxel, VoxelHash> m_voxels;
};

}
