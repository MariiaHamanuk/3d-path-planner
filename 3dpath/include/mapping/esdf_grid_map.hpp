#pragma once

#include "mapping/incremental_esdf.hpp"
#include "mapping/log_odds_grid_map.hpp"
#include "mapping/map_view.hpp"

#include <Eigen/Core>

#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace path3d {

/**
 * @brief One voxel of an EsdfGridMap update: integer grid index and its two distances, m.
 */
struct EsdfCell {
	std::int32_t x = 0;
	std::int32_t y = 0;
	std::int32_t z = 0;
	float distance = 0.0f;          ///< signed, to the nearest obstacle
	float unknown_distance = 0.0f;  ///< to the nearest unknown voxel
};

/**
 * @brief Update of an EsdfGridMap: the occupancy part (a LogOddsUpdate) and the distances. A keyframe
 * holds every voxel with distances other than its default (EsdfGridMap::defaults()); a diff holds
 * the voxels whose distances changed, a voxel with the default distances among them.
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
 * @brief Log-odds occupancy grid with two distance fields on the same voxels (see IncrementalEsdf,
 * which the EsdfMapper uses to compute them):
 *
 *   distance()          the signed distance between voxel centers: to the nearest occupied voxel
 *                       outside obstacles, minus the distance to the nearest voxel that is not
 *                       occupied inside them, clamped to +-max_distance
 *   unknown_distance()  the distance to the nearest unknown voxel, clamped to max_distance (0 in
 *                       unknown space)
 *
 * Occupancy queries answer exactly as LogOddsGridMap. With both distances a ball query needs no
 * scan of the voxels in it: see ball_occupancy_at().
 */
class EsdfGridMap : public MapView {
public:
	using Update = EsdfUpdate;
	using Key = LogOddsGridMap::Key;
	using Distances = IncrementalEsdf::Distances;

	/// Keyframe: replaces the contents. Diff: overwrites the listed voxels.
	void apply(const Update& update) {
		m_occupancy.apply(update.occupancy);
		apply_distances(update);
	}

	/// apply() that also appends to `changes` every voxel whose Occupancy it changes (see
	/// ChangeReportingMap). Only the occupancy part can change an Occupancy.
	void apply(const Update& update, std::vector<VoxelChange>& changes) {
		m_occupancy.apply(update.occupancy, changes);
		apply_distances(update);
	}

	double resolution() const { return m_occupancy.resolution(); }
	Eigen::Vector3i index_of(const Eigen::Vector3d& p) const { return m_occupancy.index_of(p); }
	Eigen::Vector3d center_of(const Eigen::Vector3i& index) const { return m_occupancy.center_of(index); }
	Occupancy occupancy_at(const Eigen::Vector3i& index) const { return m_occupancy.occupancy_at(index); }
	Occupancy occupancy(const Eigen::Vector3d& p) const { return m_occupancy.occupancy(p); }

	/// The distances of a voxel that is far from everything: max_distance (minus it inside an
	/// obstacle), and 0 from unknown space if the voxel is unknown itself.
	EsdfDistances defaults(Occupancy occupancy) const {
		const float far = static_cast<float>(m_max_distance);
		return {occupancy == Occupancy::Occupied ? -far : far, occupancy == Occupancy::Unknown ? 0.0f : far};
	}

	/// The signed distance of the voxel to the nearest obstacle, m.
	double distance_at(const Eigen::Vector3i& index) const {
		const auto it = m_distances.find(LogOddsGridMap::key_of(index));
		return it != m_distances.end() ? it->second.distance : defaults(occupancy_at(index)).distance;
	}
	/// The signed distance of the voxel `p` is in, m.
	double distance(const Eigen::Vector3d& p) const { return distance_at(index_of(p)); }
	/// The distance of the voxel to the nearest unknown voxel, m (0 if it is unknown itself).
	double unknown_distance_at(const Eigen::Vector3i& index) const {
		const auto it = m_distances.find(LogOddsGridMap::key_of(index));
		return it != m_distances.end() ? it->second.unknown_distance : defaults(occupancy_at(index)).unknown_distance;
	}
	double unknown_distance(const Eigen::Vector3d& p) const { return unknown_distance_at(index_of(p)); }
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
	/// LogOddsGridMap::ball_occupancy_at() but from the two distances, without a scan: Occupied if an
	/// obstacle is that close, else Unknown if unknown space is, else Free. The radius is widened by
	/// kDistanceError, so the answer is the scan's unless an obstacle is within that of the ball's
	/// edge, where it may be more cautious. The distances stop at max_distance: a ball that reaches
	/// that far is scanned instead.
	Occupancy ball_occupancy_at(const Eigen::Vector3i& index, int radius_voxels) const {
		const double reach = (radius_voxels + kDistanceError) * resolution();
		if (reach >= m_max_distance) return m_occupancy.ball_occupancy_at(index, radius_voxels);
		const auto it = m_distances.find(LogOddsGridMap::key_of(index));
		const EsdfDistances distances = it != m_distances.end() ? it->second : defaults(occupancy_at(index));
		if (distances.distance <= reach) return Occupancy::Occupied;
		if (distances.unknown_distance <= reach) return Occupancy::Unknown;
		return Occupancy::Free;
	}
	/// The same for a ball of `radius` m around `p`: the radius is rounded up to whole voxels.
	Occupancy ball_occupancy(const Eigen::Vector3d& p, double radius) const {
		return ball_occupancy_at(index_of(p), static_cast<int>(std::ceil(radius / resolution())));
	}

	double max_distance() const { return m_max_distance; }
	/// Every voxel whose distances are not its defaults().
	const Distances& distances() const { return m_distances; }
	/// The occupancy part.
	const LogOddsGridMap& occupancy_grid() const { return m_occupancy; }

	/// Slack of the ball query, in voxels. It covers float rounding of the distances (an obstacle
	/// exactly on the edge of the ball must count), and the computed distances being a little longer
	/// than exact, which the tests never saw but a wavefront that carries the closest site allows.
	static constexpr double kDistanceError = 0.1;

private:
	/// The distance part of apply(); runs after the occupancy part, the defaults depend on it.
	void apply_distances(const Update& update) {
		if (update.keyframe) {
			m_distances.clear();
			m_max_distance = update.max_distance;
		}
		for (const EsdfCell& cell : update.distances) {
			const Eigen::Vector3i index(cell.x, cell.y, cell.z);
			const Key key = LogOddsGridMap::key_of(index);
			const EsdfDistances distances{cell.distance, cell.unknown_distance};
			if (distances == defaults(m_occupancy.occupancy_at(index))) {
				m_distances.erase(key);
			} else {
				m_distances[key] = distances;
			}
		}
		stamp = update.stamp;
		version = update.to_version;
	}

	LogOddsGridMap m_occupancy;
	double m_max_distance = 2.0;
	Distances m_distances;
};

}
