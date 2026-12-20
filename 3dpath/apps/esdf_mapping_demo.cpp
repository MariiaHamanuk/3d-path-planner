/** @file esdf_mapping_demo.cpp
 * @brief Builds the signed distance field (ESDF) from the depth camera and shows it in Foxglove.
 * SimReader ─► SensorTopics ─► MappingThread(EsdfMapper) ─► map updates ─► MapClient ─► status line
 *                                                                      └─► EsdfMapVisualizer ─► Foxglove
 * Usage: ros2 run path3d esdf_mapping_demo [world]      (world = default | city)
 *
 * Foxglove topics: /esdf/occupied_voxels (the obstacles) and /esdf/distance_cloud (every voxel
 * within max_distance of an obstacle; color it by intensity = signed distance, m). Nothing flies:
 * move the drone yourself (QGroundControl or MAVProxy) to map more.
 */
#include "io/sim_reader.hpp"
#include "mapping/esdf_mapper.hpp"
#include "pipeline/clients.hpp"
#include "pipeline/threads.hpp"
#include "visualization/esdf_map_visualizer.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>

using namespace std::chrono_literals;

namespace {

std::atomic<bool> g_interrupted{false};
void on_signal(int) { g_interrupted = true; }

}

int main(int argc, char** argv) {
	using namespace path3d;
	const std::string world = argc > 1 ? argv[1] : "default";

	MappingConfig mapping_config;
	mapping_config.keyframe_period = 1000ms;
	mapping_config.publish_period = 0.1;

	/// Declared in dependency order: destroyed in reverse, so the reader stops first.
	SensorTopics sensors;
	Topic<EsdfGridMap::Update> map_updates;
	/// A reader of the map, as a planner would be (created before the mapper publishes).
	MapClient<EsdfGridMap> map_client(map_updates);
	EsdfMapper mapper({.log_odds = {.resolution = 0.5, .max_range = 30.0}, .max_distance = 2.0});
	MappingThread<EsdfGridMap> mapping(sensors, mapper, map_updates, mapping_config);
	mapping.start();
	SimReader reader({.world_frame = world}, sensors);
	/// After the reader, which brings up ROS.
	EsdfMapVisualizer visualizer(map_updates, {.frame_id = world, .rate_hz = 5.0});
	/// After the reader: rclcpp::init installs its own.
	std::signal(SIGINT, on_signal);

	while (!g_interrupted) {
		std::this_thread::sleep_for(1s);
		map_client.sync();
		const EsdfGridMap& map = map_client.map();
		std::cout << "map v" << map.version << ": " << map.occupancy_grid().occupied_count() << " occupied, "
		          << map.distances().size() << " voxels with distances | frames " << mapping.integrated_count()
		          << " (dropped " << mapping.dropped_count() << ", unsynced " << mapping.unsynced_count() << ")\n";
	}
}
