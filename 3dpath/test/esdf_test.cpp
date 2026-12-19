#include "mapping/esdf_grid_map.hpp"
#include "mapping/esdf_mapper.hpp"
#include "mapping/incremental_esdf.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <unordered_set>

using namespace path3d;

static_assert(ReplicatedMap<EsdfGridMap>);
static_assert(GridMap<EsdfGridMap>);
static_assert(DistanceMap<EsdfGridMap>);
static_assert(GradientMap<EsdfGridMap>);
static_assert(BallOccupancyMap<EsdfGridMap>);
static_assert(GridBallOccupancyMap<EsdfGridMap>);

namespace {

using Key = IncrementalEsdf::Key;

/// The exact signed distance of `index` (resolution 1), clamped to +-max_distance.
float brute_force_distance(const std::unordered_set<Key>& occupied, const Eigen::Vector3i& index, double max_distance) {
	const bool inside = occupied.contains(LogOddsGridMap::key_of(index));
	const int reach = static_cast<int>(std::ceil(max_distance));
	double best = max_distance;
	for (int dx = -reach; dx <= reach; ++dx) {
		for (int dy = -reach; dy <= reach; ++dy) {
			for (int dz = -reach; dz <= reach; ++dz) {
				const Eigen::Vector3i other = index + Eigen::Vector3i(dx, dy, dz);
				if (occupied.contains(LogOddsGridMap::key_of(other)) == inside) continue;  // looking for the other kind
				best = std::min(best, Eigen::Vector3d(dx, dy, dz).norm());
			}
		}
	}
	return static_cast<float>(inside ? -best : best);
}

/// A drone at the origin looking along +x at a flat wall `distance` m away.
SensorFrame wall_frame(double distance, double stamp) {
	SensorFrame frame;
	frame.stamp = stamp;
	frame.depth.stamp = stamp;
	frame.depth.frame_id = FrameId::DepthCamera;
	frame.depth.image = cv::Mat(12, 16, CV_32FC1, cv::Scalar(static_cast<float>(distance)));
	frame.depth_calibration.width = 16;
	frame.depth_calibration.height = 12;
	frame.depth_calibration.K = cv::Matx33d(10, 0, 8, 0, 10, 6, 0, 0, 1);
	return frame;
}

EsdfMapperConfig test_config() {
	EsdfMapperConfig config;
	config.log_odds.pixel_stride = 1;
	config.max_distance = 1.0;
	return config;
}

/// A replica of `mapper`'s map, built from its updates.
void apply_update(EsdfMapper& mapper, EsdfGridMap& replica, bool keyframe) {
	if (auto update = mapper.make_update(keyframe)) replica.apply(*update);
}

}

TEST(IncrementalEsdf, EmptyFieldIsFarFromEverything) {
	IncrementalEsdf esdf(0.5, 2.0);
	esdf.update();
	EXPECT_FLOAT_EQ(esdf.distance(LogOddsGridMap::key_of({0, 0, 0})), 2.0f);
	EXPECT_TRUE(esdf.distances().empty());
}

TEST(IncrementalEsdf, OneObstacle) {
	IncrementalEsdf esdf(0.5, 2.0);
	esdf.set_occupied(LogOddsGridMap::key_of({0, 0, 0}), true);
	esdf.update();
	EXPECT_FLOAT_EQ(esdf.distance(LogOddsGridMap::key_of({0, 0, 0})), -0.5f);  // its neighbours are free
	EXPECT_FLOAT_EQ(esdf.distance(LogOddsGridMap::key_of({2, 0, 0})), 1.0f);
	EXPECT_FLOAT_EQ(esdf.distance(LogOddsGridMap::key_of({0, 3, 4})), 2.0f);  // 2.5 m: outside the band
	EXPECT_FLOAT_EQ(esdf.distance(LogOddsGridMap::key_of({9, 0, 0})), 2.0f);

	esdf.set_occupied(LogOddsGridMap::key_of({0, 0, 0}), false);
	esdf.update();
	EXPECT_TRUE(esdf.distances().empty());
}

TEST(IncrementalEsdf, MatchesTheExactDistanceThroughInsertionsAndDeletions) {
	constexpr double kMaxDistance = 3.0;
	IncrementalEsdf esdf(1.0, kMaxDistance);
	std::unordered_set<Key> occupied;
	std::mt19937 random(7);
	std::uniform_int_distribution<int> coordinate(0, 9);
	std::bernoulli_distribution occupy(0.6);

	for (int round = 0; round < 12; ++round) {
		for (int i = 0; i < 40; ++i) {
			const Key key = LogOddsGridMap::key_of({coordinate(random), coordinate(random), coordinate(random) / 2});
			const bool now = occupy(random);
			esdf.set_occupied(key, now);
			if (now) {
				occupied.insert(key);
			} else {
				occupied.erase(key);
			}
		}
		esdf.update();

		for (int x = -4; x <= 13; ++x) {
			for (int y = -4; y <= 13; ++y) {
				for (int z = -4; z <= 8; ++z) {
					const Eigen::Vector3i index(x, y, z);
					const float expected = brute_force_distance(occupied, index, kMaxDistance);
					const float got = esdf.distance(LogOddsGridMap::key_of(index));
					ASSERT_EQ(got < 0.0f, expected < 0.0f) << "round " << round << " at " << index.transpose();
					// Never shorter than the exact distance (it is to a real voxel), and close to it.
					ASSERT_GE(std::abs(got), std::abs(expected) - 1e-4f) << "round " << round << " at " << index.transpose();
					ASSERT_LE(std::abs(got), std::abs(expected) + 0.5f) << "round " << round << " at " << index.transpose();
				}
			}
		}
	}
}

TEST(EsdfMapper, ReplicaFromUpdatesMatchesTheMapper) {
	EsdfMapper mapper(test_config());
	EsdfGridMap replica;

	mapper.integrate(wall_frame(2.0, 1.0));
	apply_update(mapper, replica, true);
	EXPECT_GT(replica.occupancy_grid().occupied_count(), 0u);

	// The wall moves back: the old wall is cleared over a few frames (removed obstacles), the new
	// one appears (added obstacles). Diffs only.
	for (int i = 0; i < 6; ++i) {
		mapper.integrate(wall_frame(3.0, 2.0 + i));
		apply_update(mapper, replica, false);
	}
	EXPECT_EQ(replica.version, mapper.version());
	EXPECT_EQ(replica.distances(), mapper.esdf().distances());
	EXPECT_EQ(replica.occupancy(Eigen::Vector3d(2.1, 0.0, 0.0)), Occupancy::Free);
	EXPECT_EQ(replica.occupancy(Eigen::Vector3d(3.1, 0.0, 0.0)), Occupancy::Occupied);

	// A keyframe gives a fresh copy the same map.
	EsdfGridMap fresh;
	apply_update(mapper, fresh, true);
	EXPECT_EQ(fresh.distances(), replica.distances());
}

TEST(EsdfGridMap, DistanceAndGradientInFrontOfAWall) {
	EsdfMapper mapper(test_config());
	EsdfGridMap map;
	mapper.integrate(wall_frame(2.0, 1.0));
	apply_update(mapper, map, true);

	const Eigen::Vector3d in_front(1.6, 0.0, 0.0);  // the wall voxels start at x = 2.0
	EXPECT_NEAR(map.distance(in_front), 0.5, 1e-6);
	EXPECT_LT(map.gradient(in_front).x(), 0.0);  // closer to the wall along +x
	EXPECT_LT(map.distance(Eigen::Vector3d(2.1, 0.0, 0.0)), 0.0);  // inside the wall
	EXPECT_DOUBLE_EQ(map.distance(Eigen::Vector3d(-5.0, 0.0, 0.0)), map.max_distance());
}

TEST(EsdfGridMap, BallOccupancyAgreesWithTheOccupancyGrid) {
	EsdfMapper mapper(test_config());
	EsdfGridMap map;
	mapper.integrate(wall_frame(2.0, 1.0));
	apply_update(mapper, map, true);

	for (int x = -2; x <= 12; ++x) {
		for (int y = -6; y <= 6; ++y) {
			for (int radius = 0; radius <= 3; ++radius) {
				const Eigen::Vector3i index(x, y, 0);
				EXPECT_EQ(map.ball_occupancy_at(index, radius), map.occupancy_grid().ball_occupancy_at(index, radius))
				    << index.transpose() << " radius " << radius;
			}
		}
	}
}
