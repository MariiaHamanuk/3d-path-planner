#include "mapping/esdf_grid_map.hpp"
#include "mapping/esdf_mapper.hpp"
#include "mapping/incremental_esdf.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <iostream>
#include <random>
#include <string>
#include <unordered_map>

using namespace path3d;

static_assert(ReplicatedMap<EsdfGridMap>);
static_assert(GridMap<EsdfGridMap>);
static_assert(DistanceMap<EsdfGridMap>);
static_assert(GradientMap<EsdfGridMap>);
static_assert(BallOccupancyMap<EsdfGridMap>);
static_assert(GridBallOccupancyMap<EsdfGridMap>);
static_assert(ChangeReportingMap<EsdfGridMap>);

namespace {

using Key = IncrementalEsdf::Key;
using States = std::unordered_map<Key, Occupancy>;

Occupancy state_of(const States& states, const Eigen::Vector3i& index) {
	const auto it = states.find(LogOddsGridMap::key_of(index));
	return it == states.end() ? Occupancy::Unknown : it->second;
}

/// The exact distances of `index` (resolution 1), clamped to max_distance.
EsdfDistances brute_force_distances(const States& states, const Eigen::Vector3i& index, double max_distance) {
	const bool inside = state_of(states, index) == Occupancy::Occupied;
	const int reach = static_cast<int>(std::ceil(max_distance));
	double nearest_other = max_distance;  // the nearest voxel that is Occupied (outside) / not Occupied (inside)
	double nearest_unknown = max_distance;
	for (int dx = -reach; dx <= reach; ++dx) {
		for (int dy = -reach; dy <= reach; ++dy) {
			for (int dz = -reach; dz <= reach; ++dz) {
				const Occupancy other = state_of(states, index + Eigen::Vector3i(dx, dy, dz));
				const double d = Eigen::Vector3d(dx, dy, dz).norm();
				if ((other == Occupancy::Occupied) != inside) nearest_other = std::min(nearest_other, d);
				if (other == Occupancy::Unknown) nearest_unknown = std::min(nearest_unknown, d);
			}
		}
	}
	return {static_cast<float>(inside ? -nearest_other : nearest_other), static_cast<float>(nearest_unknown)};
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

/// A map with the given voxels, the way EsdfMapper builds one (resolution 1): the occupancy of the
/// voxels, and the distances computed over them.
EsdfGridMap make_map(const States& states, double max_distance) {
	IncrementalEsdf esdf(1.0, max_distance);
	EsdfUpdate update;
	update.keyframe = true;
	update.max_distance = max_distance;
	update.occupancy.keyframe = true;
	update.occupancy.resolution = 1.0;
	for (const auto& [key, state] : states) {
		esdf.set_state(key, state);
		const Eigen::Vector3i index = LogOddsGridMap::index_of_key(key);
		update.occupancy.cells.push_back({index.x(), index.y(), index.z(), state == Occupancy::Occupied ? 1.0f : -1.0f});
	}
	esdf.update();
	for (const auto& [key, distances] : esdf.distances()) {
		const Eigen::Vector3i index = LogOddsGridMap::index_of_key(key);
		update.distances.push_back({index.x(), index.y(), index.z(), distances.distance, distances.unknown_distance});
	}
	EsdfGridMap map;
	map.apply(update);
	return map;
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
	EXPECT_FLOAT_EQ(esdf.unknown_distance(LogOddsGridMap::key_of({0, 0, 0})), 0.0f);  // unknown itself
	EXPECT_TRUE(esdf.distances().empty());
}

TEST(IncrementalEsdf, OneObstacle) {
	IncrementalEsdf esdf(0.5, 2.0);
	esdf.set_state(LogOddsGridMap::key_of({0, 0, 0}), Occupancy::Occupied);
	esdf.update();
	EXPECT_FLOAT_EQ(esdf.distance(LogOddsGridMap::key_of({0, 0, 0})), -0.5f);  // its neighbours are not occupied
	EXPECT_FLOAT_EQ(esdf.distance(LogOddsGridMap::key_of({2, 0, 0})), 1.0f);
	EXPECT_FLOAT_EQ(esdf.distance(LogOddsGridMap::key_of({0, 3, 4})), 2.0f);  // 2.5 m: outside the band
	EXPECT_FLOAT_EQ(esdf.distance(LogOddsGridMap::key_of({9, 0, 0})), 2.0f);
	EXPECT_FLOAT_EQ(esdf.unknown_distance(LogOddsGridMap::key_of({0, 0, 0})), 0.5f);  // known, next to unknown space

	esdf.set_state(LogOddsGridMap::key_of({0, 0, 0}), Occupancy::Unknown);
	esdf.update();
	EXPECT_TRUE(esdf.distances().empty());
}

TEST(IncrementalEsdf, KnownRegionIsFarFromUnknownSpaceInTheMiddle) {
	IncrementalEsdf esdf(1.0, 3.0);
	for (int x = 0; x < 9; ++x) {
		for (int y = 0; y < 9; ++y) esdf.set_state(LogOddsGridMap::key_of({x, y, 0}), Occupancy::Free);
	}
	esdf.update();
	EXPECT_FLOAT_EQ(esdf.unknown_distance(LogOddsGridMap::key_of({0, 4, 0})), 1.0f);  // the edge
	EXPECT_FLOAT_EQ(esdf.unknown_distance(LogOddsGridMap::key_of({4, 4, 0})), 1.0f);  // a one-voxel layer: unknown above
	EXPECT_FLOAT_EQ(esdf.unknown_distance(LogOddsGridMap::key_of({4, 4, 5})), 0.0f);
}

class RandomChanges : public testing::TestWithParam<double> {};

TEST_P(RandomChanges, MatchesTheExactDistances) {
	const double kMaxDistance = GetParam();
	IncrementalEsdf esdf(1.0, kMaxDistance);
	States states;
	std::mt19937 random(7);
	std::uniform_int_distribution<int> coordinate(0, 9);
	std::uniform_int_distribution<int> kind(0, 2);
	float worst_excess = 0.0f;  // how much longer than exact the field got

	for (int round = 0; round < 12; ++round) {
		for (int i = 0; i < 40; ++i) {
			const Key key = LogOddsGridMap::key_of({coordinate(random), coordinate(random), coordinate(random) / 2});
			const Occupancy state = kind(random) == 0 ? Occupancy::Unknown : kind(random) == 0 ? Occupancy::Free : Occupancy::Occupied;
			esdf.set_state(key, state);
			if (state == Occupancy::Unknown) {
				states.erase(key);
			} else {
				states[key] = state;
			}
		}
		esdf.update();

		for (int x = -4; x <= 13; ++x) {
			for (int y = -4; y <= 13; ++y) {
				for (int z = -4; z <= 8; ++z) {
					const Eigen::Vector3i index(x, y, z);
					const EsdfDistances expected = brute_force_distances(states, index, kMaxDistance);
					const Key key = LogOddsGridMap::key_of(index);
					const float got = esdf.distance(key);
					const float got_unknown = esdf.unknown_distance(key);
					const std::string where = "round " + std::to_string(round) + " at " + std::to_string(x) + " " + std::to_string(y) + " " + std::to_string(z);
					ASSERT_EQ(got < 0.0f, expected.distance < 0.0f) << where;
					// Never shorter than the exact distance (it is to a real voxel), and close to it.
					ASSERT_GE(std::abs(got), std::abs(expected.distance) - 1e-4f) << where;
					ASSERT_LE(std::abs(got), std::abs(expected.distance) + 0.5f) << where;
					ASSERT_GE(got_unknown, expected.unknown_distance - 1e-4f) << where;
					ASSERT_LE(got_unknown, expected.unknown_distance + 0.5f) << where;
					worst_excess = std::max({worst_excess, std::abs(got) - std::abs(expected.distance), got_unknown - expected.unknown_distance});
				}
			}
		}
	}
	std::cout << "max_distance " << kMaxDistance << ": worst excess over the exact distance " << worst_excess << " voxels\n";
}

INSTANTIATE_TEST_SUITE_P(MaxDistances, RandomChanges, testing::Values(3.0, 6.0, 8.0));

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

TEST(EsdfGridMap, BallOccupancyIsNeverLessCautiousThanTheScan) {
	constexpr double kMaxDistance = 3.0;
	std::mt19937 random(11);
	std::uniform_int_distribution<int> coordinate(0, 11);
	std::uniform_int_distribution<int> kind(0, 9);
	const auto rank = [](Occupancy o) { return o == Occupancy::Occupied ? 2 : o == Occupancy::Unknown ? 1 : 0; };

	// Sparse obstacles in a mostly free, partly unknown box.
	States states;
	for (int x = 0; x < 12; ++x) {
		for (int y = 0; y < 12; ++y) {
			for (int z = 0; z < 6; ++z) {
				const int k = kind(random);
				if (k == 0) states[LogOddsGridMap::key_of({x, y, z})] = Occupancy::Occupied;
				else if (k <= 6) states[LogOddsGridMap::key_of({x, y, z})] = Occupancy::Free;
			}
		}
	}
	const EsdfGridMap map = make_map(states, kMaxDistance);

	int checked = 0, more_cautious = 0;
	for (int x = -1; x <= 12; ++x) {
		for (int y = -1; y <= 12; ++y) {
			for (int z = -1; z <= 6; ++z) {
				for (int radius = 0; radius <= 5; ++radius) {  // 3 and more reach the band's end: scanned
					const Eigen::Vector3i index(x, y, z);
					const Occupancy exact = map.occupancy_grid().ball_occupancy_at(index, radius);
					const Occupancy fast = map.ball_occupancy_at(index, radius);
					ASSERT_GE(rank(fast), rank(exact)) << index.transpose() << " radius " << radius;
					++checked;
					more_cautious += rank(fast) > rank(exact);
				}
			}
		}
	}
	std::cout << more_cautious << " of " << checked << " answers more cautious than the scan\n";
}
