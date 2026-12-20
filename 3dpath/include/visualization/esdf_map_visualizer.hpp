#pragma once

#include "core/config.hpp"
#include "core/threading.hpp"
#include "mapping/esdf_grid_map.hpp"
#include "pipeline/clients.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <memory>

namespace path3d {

/**
 * @brief Publishes an EsdfGridMap to ROS topics for Foxglove, from its own copy of the map (a
 * MapClient on the mapper's update topic), a few times per second and only when the map changed.
 *
 *   voxels_topic          Marker CUBE_LIST of the occupied voxels, colored by height
 *   distance_cloud_topic  PointCloud2 of every voxel in the distance band (intensity = signed
 *                         distance, m: negative inside obstacles); color it by intensity
 *
 * All are in `frame_id`, stamped with the map's sim time, and latched (transient local). As
 * LogOddsMapVisualizer: ROS-facing I/O, create it after the SimReader, which brings up ROS.
 */
class EsdfMapVisualizer : public Thread {
public:
	/**
	 * @param updates Topic the mapper publishes its updates on.
	 * @param config Topic names, frame and rate.
	 */
	EsdfMapVisualizer(Topic<EsdfGridMap::Update>& updates, const EsdfMapVisualizerConfig& config = {});
	~EsdfMapVisualizer() override;

private:
	void run() override;
	void publish(const EsdfGridMap& map);

	EsdfMapVisualizerConfig m_config;
	bool m_owns_context = false;
	MapClient<EsdfGridMap> m_client;
	std::shared_ptr<rclcpp::Node> m_node;
	rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr m_voxels_pub;
	rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_distance_pub;
};

}
