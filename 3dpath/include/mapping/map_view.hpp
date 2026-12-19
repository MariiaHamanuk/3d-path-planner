#pragma once

#include "core/communication.hpp"
#include "core/types.hpp"

#include <Eigen/Core>

#include <concepts>
#include <cstdint>
#include <vector>

namespace path3d {

/**
 * @brief Answer of an occupancy query.
 */
enum class Occupancy : std::uint8_t { Free,
                                      Occupied,
                                      Unknown };

/**
 * @brief Base of every map type: a map as of one moment, tagged with the time, version and frame it
 * describes. Planners read their own copy of it through a const reference (see ReplicatedMap
 * below), so no reader ever sees the map change under it. Derived maps add their own
 * queries; the concepts below say which queries an algorithm needs.
 */
class MapView {
public:
	TimeSec stamp = 0.0;             ///< time of the newest observation in the snapshot
	std::uint64_t version = 0;       ///< mapper version the snapshot was taken at
	FrameId frame = FrameId::World;  ///< coordinate frame of all positions

protected:
	MapView() = default;
};

/// A map type: anything derived from MapView.
template <class V>
concept MapViewType = std::derived_from<V, MapView>;

/// Message that carries a map from the mapper to its readers. What it holds is up to the map type;
/// the transport (Mapper, MappingThread, MapClient) only looks at these fields:
///   keyframe      true: the update holds the whole map and can be applied to any copy;
///                 false: a diff, applicable only to a copy at exactly `from_version`
///   from_version  version a diff builds on (unused for a keyframe)
///   to_version    version of the map after applying the update
template <class U>
concept MapUpdate = Stamped<U> && requires(const U& update) {
	{ update.from_version } -> std::convertible_to<std::uint64_t>;
	{ update.to_version } -> std::convertible_to<std::uint64_t>;
	{ update.keyframe } -> std::convertible_to<bool>;
};

/// A map that can be copied through updates: the mapper keeps the working map and publishes
/// `M::Update`s, and every reader (MapClient) keeps its own copy of M and brings it forward with
/// apply(). Every kind of map can qualify:
///   - incremental maps (voxel blocks, octree leaves, points): a diff holds only what changed, a
///     keyframe holds everything;
///   - any other copyable map: every update is a keyframe holding a full copy.
/// Contract for apply(): deterministic. It need not set `stamp` and `version`: MapClient sets them
/// to the update's `stamp` and `to_version` afterwards. Queries on a copy never change it, so a
/// reader needs no locks.
template <class M>
concept ReplicatedMap = MapViewType<M> && std::default_initializable<M> &&
                        requires(M& map, const typename M::Update& update) {
	                        requires MapUpdate<typename M::Update>;
	                        { map.apply(update) } -> std::same_as<void>;
                        };

/// A map that answers occupancy queries at a world position.
template <class V>
concept OccupancyMap = MapViewType<V> && requires(const V& map, const Eigen::Vector3d& p) {
	{ map.occupancy(p) } -> std::same_as<Occupancy>;
};

/// Regular voxel grid with integer indices (Eigen::Vector3i): enables A*, Theta*, JPS, ...
template <class V>
concept GridMap = OccupancyMap<V> &&
                  requires(const V& map, const Eigen::Vector3d& p, const Eigen::Vector3i& i) {
	                  { map.resolution() } -> std::convertible_to<double>;
	                  { map.index_of(p) } -> std::same_as<Eigen::Vector3i>;
	                  { map.center_of(i) } -> std::same_as<Eigen::Vector3d>;
	                  { map.occupancy_at(i) } -> std::same_as<Occupancy>;
                  };

/**
 * @brief A voxel whose occupancy an update changed: what it was before and what it is after.
 */
struct VoxelChange {
	Eigen::Vector3i index = Eigen::Vector3i::Zero();
	Occupancy before = Occupancy::Unknown;
	Occupancy after = Occupancy::Unknown;
};

/// A grid that can apply an update and say which voxels it changed the Occupancy of (a change of
/// the stored value that keeps the Occupancy is not one). Incremental planners (D* Lite) repair
/// their search from these instead of searching again.
template <class M>
concept ChangeReportingMap = ReplicatedMap<M> && GridMap<M> &&
                             requires(M& map, const typename M::Update& update, std::vector<VoxelChange>& changes) {
	                             { map.apply(update, changes) } -> std::same_as<void>;
                             };

/// Distance to the nearest obstacle (ESDF-like).
template <class V>
concept DistanceMap = OccupancyMap<V> && requires(const V& map, const Eigen::Vector3d& p) {
	{ map.distance(p) } -> std::convertible_to<double>;
};

/// Distance plus its gradient: enables gradient-based trajectory optimization.
template <class V>
concept GradientMap = DistanceMap<V> && requires(const V& map, const Eigen::Vector3d& p) {
	{ map.gradient(p) } -> std::convertible_to<Eigen::Vector3d>;
};

/// Of two occupancies, the one that is worse for flying: Occupied, then Unknown, then Free.
inline Occupancy worse(Occupancy a, Occupancy b) {
	const auto rank = [](Occupancy o) { return o == Occupancy::Occupied ? 2 : o == Occupancy::Unknown ? 1 : 0; };
	return rank(a) >= rank(b) ? a : b;
}

/// A map that can say what is the worst occupancy in a ball around a point (Occupied if any part
/// of it is, else Unknown if any part of it is, else Free), in the way its storage makes cheapest
/// (scan voxels, read a distance, prune a tree). It is a fact about the map; whether Unknown may
/// be flown through is for the planner to say. Queries on a copy never change it (see
/// ReplicatedMap), so the map may not cache on the fly.
template <class V>
concept BallOccupancyMap = OccupancyMap<V> && requires(const V& map, const Eigen::Vector3d& p) {
	{ map.ball_occupancy(p, 0.0) } -> std::same_as<Occupancy>;
};

/// The same on the voxel grid: the ball of `radius_voxels` voxels around a voxel index.
template <class V>
concept GridBallOccupancyMap = GridMap<V> && requires(const V& map, const Eigen::Vector3i& i) {
	{ map.ball_occupancy_at(i, 0) } -> std::same_as<Occupancy>;
};

/// The worst occupancy in the ball of `radius` m around `p`. Uses the map's own ball_occupancy()
/// when it has one; any other map is probed at `p` and at the six points `radius` away along the axes.
template <OccupancyMap M>
Occupancy ball_occupancy(const M& map, const Eigen::Vector3d& p, double radius) {
	if constexpr (BallOccupancyMap<M>) {
		return map.ball_occupancy(p, radius);
	} else {
		Occupancy result = map.occupancy(p);
		for (int axis = 0; axis < 3; ++axis) {
			const Eigen::Vector3d offset = Eigen::Vector3d::Unit(axis) * radius;
			result = worse(result, worse(map.occupancy(p + offset), map.occupancy(p - offset)));
		}
		return result;
	}
}

/// The worst occupancy in the ball of `radius_voxels` voxels around a voxel. Uses the map's own
/// ball_occupancy_at() when it has one; any other grid is probed like ball_occupancy().
template <GridMap M>
Occupancy ball_occupancy_at(const M& map, const Eigen::Vector3i& index, int radius_voxels) {
	if constexpr (GridBallOccupancyMap<M>) {
		return map.ball_occupancy_at(index, radius_voxels);
	} else {
		return ball_occupancy(map, map.center_of(index), radius_voxels * map.resolution());
	}
}

}
