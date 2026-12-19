#include "visualization/esdf_map_visualizer.hpp"

#include "ros_conversions.hpp"

#include <vector>

namespace path3d {

using detail::CloudPoint;
using detail::make_cloud;
using detail::make_cube_list;
using detail::to_ros_time;

EsdfMapVisualizer::EsdfMapVisualizer(Topic<EsdfGridMap::Update>& updates, const EsdfMapVisualizerConfig& config)
    : m_config(config), m_client(updates) {
	if (!rclcpp::ok()) {
		rclcpp::init(0, nullptr);
		m_owns_context = true;
	}
	m_node = std::make_shared<rclcpp::Node>(m_config.node_name);
	const auto qos = rclcpp::QoS(1).reliable().transient_local();
	m_voxels_pub = m_node->create_publisher<visualization_msgs::msg::Marker>(m_config.voxels_topic, qos);
	m_distance_pub = m_node->create_publisher<sensor_msgs::msg::PointCloud2>(m_config.distance_cloud_topic, qos);
	start();
}

EsdfMapVisualizer::~EsdfMapVisualizer() {
	stop();
	m_voxels_pub.reset();
	m_distance_pub.reset();
	m_node.reset();
	if (m_owns_context) rclcpp::shutdown();
}

void EsdfMapVisualizer::run() {
	Rate rate(m_config.rate_hz);
	std::uint64_t published_version = 0;
	while (running()) {
		if (m_client.sync() && m_client.map().version != published_version) {
			published_version = m_client.map().version;
			publish(m_client.map());
		}
		rate.sleep();
	}
}

void EsdfMapVisualizer::publish(const EsdfGridMap& map) {
	std_msgs::msg::Header header;
	header.frame_id = m_config.frame_id;
	header.stamp = to_ros_time(map.stamp);

	std::vector<Eigen::Vector3d> occupied;
	for (const auto& [key, value] : map.occupancy_grid().voxels()) {
		if (value > LogOddsGridMap::kOccupiedThreshold) occupied.push_back(map.center_of(LogOddsGridMap::index_of_key(key)));
	}
	m_voxels_pub->publish(make_cube_list(occupied, map.resolution(), header, "esdf_map"));

	std::vector<CloudPoint> band;
	band.reserve(map.distances().size());
	for (const auto& [key, distances] : map.distances()) {
		if (distances.distance >= static_cast<float>(map.max_distance())) continue;  // only close to unknown space
		band.push_back({map.center_of(LogOddsGridMap::index_of_key(key)), distances.distance});
	}
	m_distance_pub->publish(make_cloud(band, header));
}

}
