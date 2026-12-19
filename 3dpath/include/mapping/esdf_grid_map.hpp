#pragma once

#include "mapping/log_odds_grid_map.hpp"
#include "mapping/map_view.hpp"

#include <Eigen/Core>

#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace path3d {

/**
 * @brief One voxel of an EsdfGridMap update: integer grid index and its signed distance, m.
 */
struct EsdfCell {
	std::int32_t x = 0;
	std::int32_t y = 0;
	std::int32_t z = 0;
	float distance = 0.0f;
};

/**
 * @brief Update of an EsdfGridMap: the occupancy part (a LogOddsUpdate) and the distances. A keyframe
 * holds every stored distance; a diff holds the distances that changed. A distance of
 * +max_distance means the voxel left the band and is no longer stored.
 */
struct EsdfUpdate {
	TimeSec stamp = 0.0;
	std::uint64_t from_version = 0;
	std::uint64_t to_version = 0;
	bool keyframe = false;
	double max_distance = 2.0;  ///< m; a copy takes it from the update
	LogOddsUpdate occupancy;
	std::vector<EsdfCell> distances;
};

/**
 * @brief Log-odds occupancy grid with a signed Euclidean distance field (ESDF) on the same voxels.
 *
 * Occupancy queries answer exactly as LogOddsGridMap. distance() is the signed distance between voxel
 * centers: to the nearest occupied voxel outside obstacles, minus the distance to the nearest voxel
 * that is not occupied inside them, clamped to +-max_distance (see IncrementalEsdf, which the
 * EsdfMapper uses to compute it). Voxels not stored are +max_distance away from any obstacle.
 */
class EsdfGridMap : public MapView {
public:
	using Update = EsdfUpdate;
	using Key = LogOddsGridMap::Key;
	using Distances = std::unordered_map<Key, float, LogOddsGridMap::KeyHash>;

	/// Keyframe: replaces the contents. Diff: overwrites the listed voxels.
	void apply(const Update& update) {
		m_occupancy.apply(update.occupancy);
		if (update.keyframe) {
			m_distances.clear();
			m_max_distance = update.max_distance;
		}
		for (const EsdfCell& cell : update.distances) {
			const Key key = LogOddsGridMap::key_of({cell.x, cell.y, cell.z});
			if (cell.distance >= static_cast<float>(m_max_distance)) {
				m_distances.erase(key);
			} else {
				m_distances[key] = cell.distance;
			}
		}
		stamp = update.stamp;
		version = update.to_version;
	}

	double resolution() const { return m_occupancy.resolution(); }
	Eigen::Vector3i index_of(const Eigen::Vector3d& p) const { return m_occupancy.index_of(p); }
	Eigen::Vector3d center_of(const Eigen::Vector3i& index) const { return m_occupancy.center_of(index); }
	Occupancy occupancy_at(const Eigen::Vector3i& index) const { return m_occupancy.occupancy_at(index); }
	Occupancy occupancy(const Eigen::Vector3d& p) const { return m_occupancy.occupancy(p); }

	/// The signed distance of the voxel, m.
	double distance_at(const Eigen::Vector3i& index) const {
		const auto it = m_distances.find(LogOddsGridMap::key_of(index));
		return it == m_distances.end() ? m_max_distance : it->second;
	}
	/// The signed distance of the voxel `p` is in, m.
	double distance(const Eigen::Vector3d& p) const { return distance_at(index_of(p)); }
	/// The gradient of the distance at `p` (central differences over the neighbouring voxels).
	Eigen::Vector3d gradient(const Eigen::Vector3d& p) const {
		const Eigen::Vector3i index = index_of(p);
		Eigen::Vector3d gradient;
		for (int axis = 0; axis < 3; ++axis) {
			const Eigen::Vector3i step = Eigen::Vector3i::Unit(axis);
			gradient[axis] = (distance_at(index + step) - distance_at(index - step)) / (2.0 * resolution());
		}
		return gradient;
	}

	/// The worst occupancy of the voxels within `radius_voxels` voxels of `index`, as
	/// LogOddsGridMap::ball_occupancy_at(). The distance answers Occupied without a scan; the scan
	/// is still needed to tell Unknown from Free.
	Occupancy ball_occupancy_at(const Eigen::Vector3i& index, int radius_voxels) const {
		if (distance_at(index) <= radius_voxels * resolution()) return Occupancy::Occupied;
		return m_occupancy.ball_occupancy_at(index, radius_voxels);
	}
	/// The same for a ball of `radius` m around `p`: the radius is rounded up to whole voxels.
	Occupancy ball_occupancy(const Eigen::Vector3d& p, double radius) const {
		return ball_occupancy_at(index_of(p), static_cast<int>(std::ceil(radius / resolution())));
	}

	double max_distance() const { return m_max_distance; }
	/// Every voxel whose distance is inside the band.
	const Distances& distances() const { return m_distances; }
	/// The occupancy part.
	const LogOddsGridMap& occupancy_grid() const { return m_occupancy; }

private:
	LogOddsGridMap m_occupancy;
	double m_max_distance = 2.0;
	Distances m_distances;
};

}
