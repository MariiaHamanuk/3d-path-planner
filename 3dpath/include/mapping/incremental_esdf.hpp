#pragma once

#include "mapping/log_odds_grid_map.hpp"

#include <array>
#include <deque>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace path3d {

/**
 * @brief Signed Euclidean distance field over a voxel grid, kept up to date as voxels become
 * occupied or free.
 *
 * Distances are between voxel centers, in m. A voxel that is not occupied gets the distance to the
 * nearest occupied voxel; an occupied voxel gets minus the distance to the nearest voxel that is not
 * occupied (free or unknown). Both are clamped to +-max_distance; only voxels within the band are
 * stored, every other voxel answers +max_distance (an occupied one -max_distance).
 *
 * Two unsigned fields do the work, each a breadth-first wavefront that carries the closest site
 * from voxel to voxel (as in FIESTA, Han et al. 2019): `outside` has the occupied voxels as sites,
 * `inside` the voxels that are not occupied and spreads only into occupied ones. A site that
 * appears starts a wavefront; a site that disappears clears the voxels that used it and refills
 * them from their neighbours. The result can be slightly longer than the exact distance (by a
 * fraction of a voxel at most), never shorter: every distance is to a real site.
 *
 * Not thread-safe: call from one thread.
 */
class IncrementalEsdf {
public:
	using Key = LogOddsGridMap::Key;
	using Distances = std::unordered_map<Key, float, LogOddsGridMap::KeyHash>;

	IncrementalEsdf(double resolution, double max_distance);

	/// Queues a change of the voxel; update() applies every queued change at once.
	void set_occupied(Key key, bool occupied);
	/// Applies the queued changes and updates the distances.
	void update();

	bool occupied(Key key) const { return m_occupied.contains(key); }
	/// The signed distance of the voxel, m.
	float distance(Key key) const;
	/// Every voxel whose distance is inside the band (all occupied voxels among them).
	const Distances& distances() const { return m_signed; }
	/// The voxels whose distance changed since the previous call.
	std::vector<Key> take_changes();

	double resolution() const { return m_resolution; }
	double max_distance() const { return m_max_distance; }

private:
	enum Field { Outside = 0, Inside = 1 };

	struct Cell {
		float distance;  ///< m
		Key site;        ///< the closest site
	};
	using Cells = std::unordered_map<Key, Cell, LogOddsGridMap::KeyHash>;
	using KeySet = std::unordered_set<Key, LogOddsGridMap::KeyHash>;

	bool is_site(Field field, Key key) const { return (field == Outside) == occupied(key); }
	/// The closest site a voxel knows: itself if it is a site, else the site of its cell, if any.
	bool site_of(Field field, Key key, Key& site) const;
	float distance_between(Key a, Key b) const;
	float field_distance(Field field, Key key) const;

	/// Brings `field` up to date after the occupancy of `flipped` changed.
	void update_field(Field field, const std::vector<Key>& flipped);
	/// Gives `key` the closest site among its neighbours; true if it got one.
	bool refill(Field field, Key key);
	/// Spreads the sites of the queued voxels outwards while that makes distances shorter.
	void propagate(Field field, std::deque<Key>& queue);
	void set_cell(Field field, Key key, Cell cell);
	void erase_cell(Field field, Key key);

	double m_resolution;
	double m_max_distance;
	std::array<Eigen::Vector3i, 26> m_neighbours;
	KeySet m_occupied;
	std::unordered_map<Key, bool, LogOddsGridMap::KeyHash> m_pending;
	std::array<Cells, 2> m_cells;
	/// Voxels whose cells changed in this update(): their signed distance is recomputed.
	KeySet m_touched;
	Distances m_signed;
	KeySet m_changes;
};

}
