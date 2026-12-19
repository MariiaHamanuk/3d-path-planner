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
		while (m_positions.size() > 2 && m_positions.front().first < stamp - kHistory) m_positions.pop_front();
		m_velocity.reset();
		const auto& [newest_stamp, newest] = m_positions.back();
		for (auto it = m_positions.rbegin(); it != m_positions.rend(); ++it) {
			const TimeSec span = newest_stamp - it->first;
			if (span >= m_window - 1e-9) {
				m_velocity = (newest - it->second) / span;
				return;
			}
		}
	}

	/// Nothing until the positions span the window
	const std::optional<Eigen::Vector3d>& velocity() const { return m_velocity; }
	double speed() const { return m_velocity ? m_velocity->norm() : 0.0; }

private:
	static constexpr TimeSec kHistory = 1.0;  ///< positions kept

	TimeSec m_window;
	std::deque<std::pair<TimeSec, Eigen::Vector3d>> m_positions;
	std::optional<Eigen::Vector3d> m_velocity;
};

}  // namespace path3d
