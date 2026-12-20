#pragma once

// A depth camera that ray-casts the boxes of a Scene, for the synthetic benchmark.

#include "scenes.hpp"

#include "core/types.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include <cmath>
#include <limits>

namespace path3d {

/// A pinhole depth camera looking along the body x axis (the convention of LogOddsMapper: camera
/// x forward, y left, z up; pixels u right, v down; a pixel holds the depth along x).
struct SyntheticCameraConfig {
	int width = 160;
	int height = 120;
	double horizontal_fov = 1.5708;  ///< rad (90 degrees)
	double max_range = 40.0;         ///< farther, or no obstacle: no return (inf), m
};

class SyntheticCamera {
public:
	explicit SyntheticCamera(SyntheticCameraConfig config = {}) : m_config(config) {
		const double f = 0.5 * config.width / std::tan(0.5 * config.horizontal_fov);
		m_calibration.frame_id = FrameId::DepthCamera;
		m_calibration.width = config.width;
		m_calibration.height = config.height;
		m_calibration.K = cv::Matx33d(f, 0, 0.5 * config.width, 0, f, 0.5 * config.height, 0, 0, 1);
	}

	/// The frame the camera sees from the drone at `pose` (camera at the body origin, base_to_depth
	/// the identity).
	SensorFrame render(const Scene& scene, const StampedPose& pose) const {
		SensorFrame frame;
		frame.stamp = pose.stamp;
		frame.drone_pose = pose;
		frame.depth_calibration = m_calibration;
		frame.depth_calibration.stamp = pose.stamp;
		frame.base_to_depth.stamp = pose.stamp;
		frame.depth.stamp = pose.stamp;
		frame.depth.frame_id = FrameId::DepthCamera;
		frame.depth.image = cv::Mat(m_config.height, m_config.width, CV_32FC1);

		const Eigen::Matrix3d rotation = pose.pose.orientation.normalized().toRotationMatrix();
		const Eigen::Vector3d& origin = pose.pose.position;
		const double fx = m_calibration.fx();
		const double fy = m_calibration.fy();
		const double cx = m_calibration.cx();
		const double cy = m_calibration.cy();
		for (int v = 0; v < m_config.height; ++v) {
			float* row = frame.depth.image.ptr<float>(v);
			for (int u = 0; u < m_config.width; ++u) {
				/// the point at depth 1 along x, as LogOddsMapper un-projects it
				const Eigen::Vector3d ray_camera(1.0, -(u - cx) / fx, -(v - cy) / fy);
				const double length = ray_camera.norm();
				const Eigen::Vector3d dir = rotation * (ray_camera / length);
				const auto distance = ray_hit(scene, origin, dir, m_config.max_range * length);
				/// depth along x = distance along the ray / its length at depth 1
				row[u] = distance ? static_cast<float>(*distance / length) : std::numeric_limits<float>::infinity();
			}
		}
		return frame;
	}

	const CameraCalibration& calibration() const { return m_calibration; }

private:
	SyntheticCameraConfig m_config;
	CameraCalibration m_calibration;
};

}
