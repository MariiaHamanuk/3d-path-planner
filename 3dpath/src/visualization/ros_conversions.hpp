#pragma once

/// Helpers the map visualizers share to build their ROS messages (private to src/visualization).

#include "core/types.hpp"

#include <Eigen/Core>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace path3d::detail {

inline builtin_interfaces::msg::Time to_ros_time(TimeSec t) {
	builtin_interfaces::msg::Time out;
	const double seconds = std::floor(t);
	out.sec = static_cast<std::int32_t>(seconds);
	out.nanosec = static_cast<std::uint32_t>((t - seconds) * 1e9);
	return out;
}

/// A point of a cloud: a voxel center and the value shown as its intensity.
struct CloudPoint {
	Eigen::Vector3d center;
	float intensity;
};

inline sensor_msgs::msg::PointCloud2 make_cloud(const std::vector<CloudPoint>& points, const std_msgs::msg::Header& header) {
	sensor_msgs::msg::PointCloud2 cloud;
	cloud.header = header;
	sensor_msgs::PointCloud2Modifier modifier(cloud);
	modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
	                              sensor_msgs::msg::PointField::FLOAT32, "z", 1,
	                              sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
	                              sensor_msgs::msg::PointField::FLOAT32);
	modifier.resize(points.size());
	sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z"), intensity(cloud, "intensity");
	for (const CloudPoint& point : points) {
		*x = static_cast<float>(point.center.x());
		*y = static_cast<float>(point.center.y());
		*z = static_cast<float>(point.center.z());
		*intensity = point.intensity;
		++x;
		++y;
		++z;
		++intensity;
	}
	return cloud;
}

/// Blue (lowest) -> red (highest).
inline std_msgs::msg::ColorRGBA height_color(double t) {
	std_msgs::msg::ColorRGBA color;
	color.r = static_cast<float>(t);
	color.g = static_cast<float>(1.0 - std::abs(2.0 * t - 1.0));
	color.b = static_cast<float>(1.0 - t);
	color.a = 1.0f;
	return color;
}

/// Cubes of edge `resolution` at `centers`, colored by height.
inline visualization_msgs::msg::Marker make_cube_list(const std::vector<Eigen::Vector3d>& centers, double resolution,
                                                      const std_msgs::msg::Header& header, const std::string& ns) {
	visualization_msgs::msg::Marker marker;
	marker.header = header;
	marker.ns = ns;
	marker.id = 0;
	marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
	marker.action = visualization_msgs::msg::Marker::ADD;
	marker.pose.orientation.w = 1.0;
	marker.scale.x = marker.scale.y = marker.scale.z = resolution;
	marker.color.a = 1.0f;
	double z_min = 0.0, z_max = 0.0;
	if (!centers.empty()) {
		const auto [low, high] = std::minmax_element(centers.begin(), centers.end(),
		                                             [](const Eigen::Vector3d& a, const Eigen::Vector3d& b) { return a.z() < b.z(); });
		z_min = low->z();
		z_max = high->z();
	}
	const double z_span = std::max(z_max - z_min, 1e-6);
	marker.points.reserve(centers.size());
	marker.colors.reserve(centers.size());
	for (const Eigen::Vector3d& center : centers) {
		geometry_msgs::msg::Point point;
		point.x = center.x();
		point.y = center.y();
		point.z = center.z();
		marker.points.push_back(point);
		marker.colors.push_back(height_color((center.z() - z_min) / z_span));
	}
	return marker;
}

}
