#pragma once

#include "mapping/log_odds_grid_map.hpp"
#include "mapping/map_view.hpp"

#include <array>
#include <deque>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace path3d {

/**
 * @brief The two distances of a voxel, in m, both clamped to max_distance.
 */
struct EsdfDistances {
	/// Signed distance to the nearest obstacle: positive outside obstacles, minus the distance to the
	/// nearest voxel that is not occupied inside them.
	float distance = 0.0f;
	/// Distance to the nearest unknown voxel; 0 for a voxel that is unknown itself.
	float unknown_distance = 0.0f;

	friend bool operator==(const EsdfDistances&, const EsdfDistances&) = default;
};

/**
 * @brief Distance fields over a voxel grid, kept up to date as voxels are observed, become
 * occupied or become free: the signed distance to the nearest obstacle, and the distance to the
 * nearest unknown voxel.
 *
 * Every voxel is Free, Occupied or Unknown (the default: a voxel nobody set). Distances are between
 * voxel centers, in m, clamped to max_distance. Only the values that differ from what the voxel's
 * state implies are stored (see defaults()): a voxel far from everything stores nothing.
 *
 * Three unsigned fields do the work, each a breadth-first wavefront that carries the closest site
 * from voxel to voxel (as in FIESTA, Han et al. 2019). A field has its sites and spreads only into
 * the voxels that are not sites:
 *
 *   Occupied     sites: occupied voxels      the distance outside obstacles
 *   NotOccupied  sites: voxels not occupied  the distance inside obstacles
 *   Unobserved   sites: unknown voxels       the distance of known voxels to unknown space
 *
 * A site that appears starts a wavefront; a site that disappears clears the voxels that used it and
 * refills them from their neighbours. The result can be slightly longer than the exact distance,
 * never shorter: every distance is to a real site.
 *
 * Not thread-safe: call from one thread.
 */
class IncrementalEsdf {
public:
	using Key = LogOddsGridMap::Key;
	using Distances = std::unordered_map<Key, EsdfDistances, LogOddsGridMap::KeyHash>;

	IncrementalEsdf(double resolution, double max_distance);

	/// Queues a change of the voxel; update() applies every queued change at once. Unknown forgets
	/// the voxel.
	void set_state(Key key, Occupancy state);
	/// Applies the queued changes and updates the distances.
	void update();

	Occupancy state(Key key) const;
	/// The signed distance to the nearest obstacle, m.
	float distance(Key key) const;
	/// The distance to the nearest unknown voxel, m.
	float unknown_distance(Key key) const;
	/// The voxels whose distances differ from defaults(): the rest of the voxels have those.
	const Distances& distances() const { return m_stored; }
	/// What a voxel in `state` has when it is far from everything: max_distance (minus it inside an
	/// obstacle), and 0 from unknown space if it is unknown itself.
	EsdfDistances defaults(Occupancy state) const;
	/// The voxels whose distances (or state) changed since the previous call.
	std::vector<Key> take_changes();

	double resolution() const { return m_resolution; }
	double max_distance() const { return m_max_distance; }

private:
	enum Field { Occupied = 0, NotOccupied = 1, Unobserved = 2 };

	struct Cell {
		float distance;  ///< m
		Key site;        ///< the closest site
	};
	using Cells = std::unordered_map<Key, Cell, LogOddsGridMap::KeyHash>;
	using KeySet = std::unordered_set<Key, LogOddsGridMap::KeyHash>;

	struct Flip {
		Key key;
		Occupancy from;
		Occupancy to;
	};

	static bool is_site_state(Field field, Occupancy state);
	bool is_site(Field field, Key key) const { return is_site_state(field, state(key)); }
	/// The closest site a voxel knows: itself if it is a site, else the site of its cell, if any.
	bool site_of(Field field, Key key, Key& site) const;
	float distance_between(Key a, Key b) const;
	/// 0 for a site, infinity for a voxel with no cell.
	float field_distance(Field field, Key key) const;
	/// The distances of the voxel from the three fields.
	EsdfDistances compute(Key key) const;

	/// Brings `field` up to date after the voxels in `flips` changed state.
	void update_field(Field field, const std::vector<Flip>& flips);
	/// Gives `key` the closest site among its neighbours; true if it got one.
	bool refill(Field field, Key key);
	/// Spreads the sites of the queued voxels outwards while that makes distances shorter.
	void propagate(Field field, std::deque<Key>& queue);
	void set_cell(Field field, Key key, Cell cell);
	void erase_cell(Field field, Key key);

	double m_resolution;
	double m_max_distance;
	std::array<Eigen::Vector3i, 26> m_neighbours;
	/// The known voxels (Free or Occupied), true for Occupied.
	std::unordered_map<Key, bool, LogOddsGridMap::KeyHash> m_voxels;
	std::unordered_map<Key, Occupancy, LogOddsGridMap::KeyHash> m_pending;
	std::array<Cells, 3> m_cells;
	/// Voxels whose cells or state changed in this update(): their distances are recomputed.
	KeySet m_touched;
	Distances m_stored;
	KeySet m_changes;
};

}
