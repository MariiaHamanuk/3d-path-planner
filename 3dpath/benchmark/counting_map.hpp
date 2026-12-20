#pragma once

// A map that counts the planners' clearance checks, for the synthetic benchmark.

#include "mapping/map_view.hpp"

#include <Eigen/Core>

#include <cstddef>

namespace path3d {

/**
 * @brief Map M that counts its ball_occupancy_at() / ball_occupancy() calls: the clearance checks of
 * every planner (passability.hpp calls them through map_view.hpp, which picks these over M's).
 *
 * It is M in everything else (Update, apply(), the concepts), so MapClient<CountingMap<M>> reads the
 * same updates as MapClient<M>. The count is shared by all CountingMap<M> of one M and is not
 * thread-safe: the benchmark flies in lockstep on one thread. Counting adds no timing; time a check
 * on the M itself (as_map()).
 */
template <class M>
class CountingMap : public M {
public:
	Occupancy ball_occupancy_at(const Eigen::Vector3i& index, int radius_voxels) const {
		++s_checks;
		return M::ball_occupancy_at(index, radius_voxels);
	}

	Occupancy ball_occupancy(const Eigen::Vector3d& p, double radius) const {
		++s_checks;
		return M::ball_occupancy(p, radius);
	}

	/// The map without counting.
	const M& as_map() const { return *this; }

	static std::size_t checks() { return s_checks; }
	static void reset_checks() { s_checks = 0; }

private:
	inline static std::size_t s_checks = 0;
};

}
