#pragma once

#include "core/types.hpp"

#include <Eigen/Core>

#include <deque>
#include <optional>
#include <utility>

namespace path3d {

/// The drone's velocity: its displacement over the last `window` seconds of positions.
class VelocityEstimator {
public:
	explicit VelocityEstimator(TimeSec window) : m_window(window) {}

	/// Adds a position; one not newer than the last is ignored.
	void add(TimeSec stamp, const Eigen::Vector3d& position) {
		if (m_positions.empty() || stamp > m_positions.back().first) m_positions.emplace_back(stamp, position);
		const auto& [newest_stamp, newest] = m_positions.back();
		const auto spans_window = [&](TimeSec t) { return newest_stamp - t >= m_window - 1e-9; };
		while (m_positions.size() > 2 && spans_window(m_positions[1].first)) m_positions.pop_front();
		const auto& [oldest_stamp, oldest] = m_positions.front();
		m_velocity.reset();
		if (m_positions.size() > 1 && spans_window(oldest_stamp)) m_velocity = (newest - oldest) / (newest_stamp - oldest_stamp);
	}

	/// Nothing until the positions span the window
	const std::optional<Eigen::Vector3d>& velocity() const { return m_velocity; }
	double speed() const { return m_velocity ? m_velocity->norm() : 0.0; }

private:
	TimeSec m_window;
	std::deque<std::pair<TimeSec, Eigen::Vector3d>> m_positions;
	std::optional<Eigen::Vector3d> m_velocity;
};

}
