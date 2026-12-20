#include "counting_map.hpp"
#include "scenes.hpp"
#include "synthetic_camera.hpp"
#include "synthetic_flight.hpp"

#include "mapping/esdf_grid_map.hpp"
#include "mapping/esdf_mapper.hpp"
#include "mapping/log_odds_grid_map.hpp"
#include "mapping/log_odds_mapper.hpp"
#include "pipeline/clients.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <string>

using namespace path3d;

static_assert(ReplicatedMap<CountingMap<LogOddsGridMap>> && GridBallOccupancyMap<CountingMap<LogOddsGridMap>>);
static_assert(ReplicatedMap<CountingMap<EsdfGridMap>> && GridBallOccupancyMap<CountingMap<EsdfGridMap>>);
static_assert(ChangeReportingMap<CountingMap<LogOddsGridMap>> && ChangeReportingMap<CountingMap<EsdfGridMap>>);

namespace {

/// A 2 m thick wall across x 10-12 m.
Scene wall_scene() {
	Scene scene;
	scene.name = "test_wall";
	scene.obstacles.push_back({Eigen::Vector3d(10, -5, 0), Eigen::Vector3d(12, 5, 10)});
	return scene;
}

}

TEST(Scenes, ClearanceIsTheSignedDistanceToTheNearestBox) {
	const Scene scene = wall_scene();
	EXPECT_DOUBLE_EQ(clearance(scene, {7, 0, 5}), 3.0);
	EXPECT_DOUBLE_EQ(clearance(scene, {11, 0, 5}), -1.0);
	EXPECT_DOUBLE_EQ(clearance(scene, {13, 8, 5}), std::hypot(1.0, 3.0));
}

TEST(Scenes, RayHitsTheNearestFaceOrNothing) {
	const Scene scene = wall_scene();
	EXPECT_DOUBLE_EQ(ray_hit(scene, {0, 0, 5}, {1, 0, 0}, 40.0).value(), 10.0);
	EXPECT_FALSE(ray_hit(scene, {0, 0, 5}, {-1, 0, 0}, 40.0));
	EXPECT_FALSE(ray_hit(scene, {0, 0, 5}, {1, 0, 0}, 9.0));
}

TEST(SyntheticCamera, SeesTheWallAtItsDepthAndNothingBehindTheDrone) {
	const SyntheticCamera camera;
	StampedPose pose;
	pose.pose.position = Eigen::Vector3d(0, 0, 5);
	const SensorFrame ahead = camera.render(wall_scene(), pose);
	const int u = ahead.depth.image.cols / 2;
	const int v = ahead.depth.image.rows / 2;
	EXPECT_NEAR(ahead.depth.image.at<float>(v, u), 10.0f, 1e-4);
	/// a pixel off the axis still holds the depth along x, not the length of its ray
	EXPECT_NEAR(ahead.depth.image.at<float>(v, u + u / 4), 10.0f, 1e-4);  // 2.5 m to the side at the wall

	pose.pose.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()));
	const SensorFrame behind = camera.render(wall_scene(), pose);
	EXPECT_TRUE(std::isinf(behind.depth.image.at<float>(v, u)));
}

TEST(SyntheticCamera, TheMapperPutsTheWallWhereItIs) {
	const SyntheticCamera camera;
	StampedPose pose;
	pose.pose.position = Eigen::Vector3d(0, 0, 5);
	LogOddsMapper mapper({.resolution = 0.5, .max_range = 30.0});
	for (int i = 0; i < 3; ++i) mapper.integrate(camera.render(wall_scene(), pose));
	EXPECT_EQ(mapper.map().occupancy({10.2, 0.0, 5.0}), Occupancy::Occupied);
	EXPECT_EQ(mapper.map().occupancy({6.0, 0.0, 5.0}), Occupancy::Free);
}

TEST(CountingMap, CountsEveryClearanceCheckOnce) {
	CountingMap<EsdfGridMap>::reset_checks();
	const CountingMap<EsdfGridMap> map;
	ball_occupancy_at(map, Eigen::Vector3i(0, 0, 0), 2);
	ball_occupancy(map, Eigen::Vector3d(1, 1, 1), 1.0);
	EXPECT_EQ(CountingMap<EsdfGridMap>::checks(), 2u);
}

TEST(SyntheticFlight, AStarFliesTheSceneOnBothMapsWithoutTouchingAnything) {
	for (const Scene& scene : benchmark_scenes()) {
		if (scene.name != "open_field" && scene.name != "wall") continue;
		SCOPED_TRACE(scene.name);
		FlightConfig config;
		config.global.margin = 1.0;
		config.check_samples = 1000;
		const LogOddsMapperConfig mapper_config{.resolution = 0.5, .max_range = 30.0};

		LogOddsMapper log_odds(mapper_config);
		const FlightResult on_grid = fly<LogOddsGridMap>(scene, log_odds, "astar", config);
		EsdfMapper esdf({.log_odds = mapper_config, .max_distance = 2.0});
		const FlightResult on_esdf = fly<EsdfGridMap>(scene, esdf, "astar", config);
		for (const FlightResult& result : {on_grid, on_esdf}) {
			EXPECT_TRUE(result.arrived);
			EXPECT_EQ(result.collisions, 0);
			EXPECT_GT(result.min_clearance_m, 0.0);
			EXPECT_GT(result.checks, 0u);
			EXPECT_GE(result.plans, 1);
		}
		EXPECT_GT(on_esdf.distance_voxels, 0u);
	}
}
