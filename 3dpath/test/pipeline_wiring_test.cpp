#include "pipeline/pipeline.hpp"
#include "fake_vehicle.hpp"
#include "mapping/esdf_mapper.hpp"
#include "mapping/log_odds_mapper.hpp"
#include "planning/global/grid_global_planners.hpp"
#include "planning/global/line_global_planner.hpp"
#include "planning/global/sampling_global_planners.hpp"
#include "planning/local/line_local_planner.hpp"
#include "planning/local/trajectory_local_planner.hpp"

#include <gtest/gtest.h>

#include <memory>

using namespace path3d;
using path3d::test::FakeVehicle;

namespace {

using TestPipeline = Pipeline<LogOddsGridMap>;

/// Reader that publishes nothing: the test drives the topics itself.
class FakeReader : public Reader {
public:
	explicit FakeReader(SensorTopics& out) : Reader(out) {}
};

/**
 * @brief Factories for a Pipeline with fake I/O and the given planner factories. `vehicle` is set to
 * the vehicle the Pipeline builds, so the test can publish its state.
 */
TestPipeline::Factories fake_factories(FakeVehicle*& vehicle, decltype(TestPipeline::Factories::global_planner) global,
                                     decltype(TestPipeline::Factories::local_planner) local) {
	return {
	    .mapper = [] { return std::make_unique<LogOddsMapper>(); },
	    .reader = [](SensorTopics& out) { return std::make_unique<FakeReader>(out); },
	    .vehicle =
	        [&vehicle](Topic<StampedPose>&, Topic<VehicleState>& state_out) {
		        auto fake = std::make_unique<FakeVehicle>(state_out);
		        vehicle = fake.get();
		        return fake;
	        },
	    .global_planner = std::move(global),
	    .local_planner = std::move(local),
	};
}

/// Factories with the Line planners.
TestPipeline::Factories line_factories(FakeVehicle*& vehicle) {
	return fake_factories(
	    vehicle, [](MapClient<LogOddsGridMap>& map, UavClient& uav, const Eigen::Vector3d& goal) { return std::make_unique<LineGlobalPlanner>(map, uav, goal); },
	    [](MapClient<LogOddsGridMap>& map, UavClient& uav) { return std::make_unique<LineLocalPlanner>(map, uav); });
}

/// TrajectoryLocalPlanner whose global margin matches the global planner's 1 m.
std::unique_ptr<TestPipeline::LocalPlannerT> trajectory_planner(MapClient<LogOddsGridMap>& map, UavClient& uav) {
	TrajectoryLocalPlannerConfig config;
	config.global_margin = 1.0;
	return std::make_unique<TrajectoryLocalPlanner<LogOddsGridMap>>(map, uav, config);
}

SearchPlannerConfig search_config() {
	SearchPlannerConfig config;
	config.margin = 1.0;
	return config;
}

VehicleState flying_state() {
	return VehicleState{.connected = true, .armed = true, .frames_ready = true, .mode = FlightMode::External};
}

}

TEST(Pipeline, FlyingFollowsTheVehicleState) {
	FakeVehicle* vehicle = nullptr;
	TestPipeline pipeline(line_factories(vehicle));
	ASSERT_NE(vehicle, nullptr);
	EXPECT_FALSE(pipeline.vehicle_state());
	EXPECT_FALSE(pipeline.flying());

	vehicle->report(flying_state());
	EXPECT_TRUE(pipeline.flying());

	VehicleState disarmed = flying_state();
	disarmed.armed = false;
	vehicle->report(disarmed);
	EXPECT_FALSE(pipeline.flying());
}

TEST(Pipeline, FlyToStartsThePlanningThreads) {
	FakeVehicle* vehicle = nullptr;
	TestPipeline pipeline(line_factories(vehicle));
	pipeline.fly_to(Eigen::Vector3d(5.0, 0.0, 2.0));
	EXPECT_FALSE(pipeline.global_thread().failed());
	EXPECT_FALSE(pipeline.local_thread().failed());
	pipeline.stop();
	pipeline.stop();
}

TEST(Pipeline, BuildsWithSearchAndTrajectoryPlanners) {
	FakeVehicle* vehicle = nullptr;
	TestPipeline pipeline(fake_factories(
	    vehicle,
	    [](MapClient<LogOddsGridMap>& map, UavClient& uav, const Eigen::Vector3d& goal) { return std::make_unique<AStarGlobalPlanner<LogOddsGridMap>>(map, uav, goal, search_config()); },
	    trajectory_planner));
	pipeline.fly_to(Eigen::Vector3d(5.0, 0.0, 2.0));
	pipeline.stop();
	EXPECT_FALSE(pipeline.local_thread().failed());
}

TEST(Pipeline, BuildsWithASamplingPlanner) {
	FakeVehicle* vehicle = nullptr;
	TestPipeline pipeline(fake_factories(
	    vehicle,
	    [](MapClient<LogOddsGridMap>& map, UavClient& uav, const Eigen::Vector3d& goal) {
		    return std::make_unique<RrtConnectGlobalPlanner<LogOddsGridMap>>(map, uav, goal, search_config());
	    },
	    trajectory_planner));
	pipeline.fly_to(Eigen::Vector3d(5.0, 0.0, 2.0));
	pipeline.stop();
	EXPECT_FALSE(pipeline.global_thread().failed());
}

TEST(Pipeline, BuildsOnTheDistanceField) {
	FakeVehicle* vehicle = nullptr;
	Pipeline<EsdfGridMap> pipeline({
	    .mapper = [] { return std::make_unique<EsdfMapper>(); },
	    .reader = [](SensorTopics& out) { return std::make_unique<FakeReader>(out); },
	    .vehicle =
	        [&vehicle](Topic<StampedPose>&, Topic<VehicleState>& state_out) {
		        auto fake = std::make_unique<FakeVehicle>(state_out);
		        vehicle = fake.get();
		        return fake;
	        },
	    .global_planner =
	        [](MapClient<EsdfGridMap>& map, UavClient& uav, const Eigen::Vector3d& goal) {
		        return std::make_unique<AStarGlobalPlanner<EsdfGridMap>>(map, uav, goal, search_config());
	        },
	    .local_planner =
	        [](MapClient<EsdfGridMap>& map, UavClient& uav) {
		        TrajectoryLocalPlannerConfig config;
		        config.global_margin = 1.0;
		        return std::make_unique<TrajectoryLocalPlanner<EsdfGridMap>>(map, uav, config);
	        },
	});
	pipeline.fly_to(Eigen::Vector3d(5.0, 0.0, 2.0));
	pipeline.stop();
	EXPECT_FALSE(pipeline.global_thread().failed());
	EXPECT_FALSE(pipeline.local_thread().failed());
}
