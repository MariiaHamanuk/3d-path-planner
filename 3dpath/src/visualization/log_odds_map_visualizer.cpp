#include "visualization/log_odds_map_visualizer.hpp"

#include "ros_conversions.hpp"

#include <vector>

namespace path3d {

using detail::CloudPoint;
using detail::make_cloud;
using detail::make_cube_list;
using detail::to_ros_time;

LogOddsMapVisualizer::LogOddsMapVisualizer(Topic<LogOddsGridMap::Update>& updates,
                                           const LogOddsMapVisualizerConfig& config)
    : m_config(config), m_client(updates) {
	if (!rclcpp::ok()) {
		rclcpp::init(0, nullptr);
		m_owns_context = true;
	}
	m_node = std::make_shared<rclcpp::Node>(m_config.node_name);
	const auto qos = rclcpp::QoS(1).reliable().transient_local();
	m_occupied_pub = m_node->create_publisher<sensor_msgs::msg::PointCloud2>(
	    m_config.occupied_cloud_topic, qos);
	m_voxels_pub = m_node->create_publisher<visualization_msgs::msg::Marker>(
	    m_config.voxels_topic, qos);
	if (m_config.publish_free) {
		m_free_pub = m_node->create_publisher<sensor_msgs::msg::PointCloud2>(
		    m_config.free_cloud_topic, qos);
	}
	start();
}

LogOddsMapVisualizer::~LogOddsMapVisualizer() {
	stop();
	m_occupied_pub.reset();
	m_free_pub.reset();
	m_voxels_pub.reset();
	m_node.reset();
	if (m_owns_context) rclcpp::shutdown();
}

void LogOddsMapVisualizer::run() {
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

void LogOddsMapVisualizer::publish(const LogOddsGridMap& map) {
	std_msgs::msg::Header header;
	header.frame_id = m_config.frame_id;
	header.stamp = to_ros_time(map.stamp);

	std::vector<CloudPoint> occupied, free;
	for (const auto& [key, value] : map.voxels()) {
		const CloudPoint point{map.center_of(LogOddsGridMap::index_of_key(key)), value};
		if (value > LogOddsGridMap::kOccupiedThreshold) {
			occupied.push_back(point);
		} else if (m_free_pub) {
			free.push_back(point);
		}
	}

	m_occupied_pub->publish(make_cloud(occupied, header));
	if (m_free_pub) m_free_pub->publish(make_cloud(free, header));

	std::vector<Eigen::Vector3d> centers;
	centers.reserve(occupied.size());
	for (const CloudPoint& point : occupied) centers.push_back(point.center);
	m_voxels_pub->publish(make_cube_list(centers, map.resolution(), header, "log_odds_map"));
}

}
