#pragma once

#include "mapping/map_view.hpp"

#include <Eigen/Core>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace path3d {

/**
 * @brief One voxel of a LogOddsGridMap update: integer grid index and its log-odds of occupancy.
 */
struct LogOddsCell {
	std::int32_t x = 0;
	std::int32_t y = 0;
	std::int32_t z = 0;
	float log_odds = 0.0f;
};

/**
 * @brief Update of a LogOddsGridMap. A keyframe holds every observed voxel; a diff holds the voxels
 * whose value changed (with their new values).
 */
struct LogOddsUpdate {
	TimeSec stamp = 0.0;
	std::uint64_t from_version = 0;
	std::uint64_t to_version = 0;
	bool keyframe = false;
	double resolution = 0.25;  ///< voxel edge, m; a copy takes it from the update
	std::vector<LogOddsCell> cells;
};

/**
 * @brief Sparse 3D occupancy grid in the world frame. A voxel stores the log-odds of being
 * occupied; a voxel that was never observed is not stored and answers Unknown. Voxel (i, j, k)
 * covers [i, i + 1) * resolution along each axis.
 */
class LogOddsGridMap : public MapView {
public:
	using Update = LogOddsUpdate;

	/// Log-odds above this count as occupied, at or below it as free.
	static constexpr float kOccupiedThreshold = 0.0f;

	LogOddsGridMap() = default;
	explicit LogOddsGridMap(double resolution) : m_resolution(resolution) {}

	/// Keyframe: replaces the contents (and the resolution). Diff: overwrites the listed voxels.
	void apply(const Update& update) {
		if (update.keyframe) {
			m_voxels.clear();
			m_resolution = update.resolution;
		}
		for (const LogOddsCell& cell : update.cells) {
			m_voxels[key_of({cell.x, cell.y, cell.z})] = cell.log_odds;
		}
		stamp = update.stamp;
		version = update.to_version;
	}

	/// apply() that also appends to `changes` every voxel whose Occupancy it changes (see
	/// ChangeReportingMap). A keyframe is compared with the contents it replaces: a voxel it no
	/// longer holds becomes Unknown. A keyframe with another resolution re-indexes a map that holds
	/// voxels; its changes are not reported then (compare resolution() before and after).
	void apply(const Update& update, std::vector<VoxelChange>& changes) {
		if (update.keyframe) {
			if (update.resolution == m_resolution || m_voxels.empty()) report_keyframe_changes(update, changes);
			apply(update);
			return;
		}
		for (const LogOddsCell& cell : update.cells) {
			const Eigen::Vector3i index(cell.x, cell.y, cell.z);
			const auto [it, inserted] = m_voxels.try_emplace(key_of(index), cell.log_odds);
			const Occupancy before = inserted ? Occupancy::Unknown : occupancy_of(it->second);
			it->second = cell.log_odds;
			if (const Occupancy after = occupancy_of(cell.log_odds); after != before) changes.push_back({index, before, after});
		}
		stamp = update.stamp;
		version = update.to_version;
	}

	double resolution() const { return m_resolution; }
	Eigen::Vector3i index_of(const Eigen::Vector3d& p) const {
		return {static_cast<int>(std::floor(p.x() / m_resolution)),
		        static_cast<int>(std::floor(p.y() / m_resolution)),
		        static_cast<int>(std::floor(p.z() / m_resolution))};
	}
	Eigen::Vector3d center_of(const Eigen::Vector3i& index) const {
		return (index.cast<double>().array() + 0.5).matrix() * m_resolution;
	}

	Occupancy occupancy_at(const Eigen::Vector3i& index) const {
		const auto it = m_voxels.find(key_of(index));
		if (it == m_voxels.end()) return Occupancy::Unknown;
		return occupancy_of(it->second);
	}
	Occupancy occupancy(const Eigen::Vector3d& p) const { return occupancy_at(index_of(p)); }

	/// The worst occupancy of the voxels within `radius_voxels` voxels of `index` (a ball): Occupied
	/// if any is, else Unknown if any is, else Free. The scan stops at the first Occupied voxel.
	Occupancy ball_occupancy_at(const Eigen::Vector3i& index, int radius_voxels) const {
		Occupancy result = Occupancy::Free;
		for (int dx = -radius_voxels; dx <= radius_voxels; ++dx) {
			for (int dy = -radius_voxels; dy <= radius_voxels; ++dy) {
				for (int dz = -radius_voxels; dz <= radius_voxels; ++dz) {
					if (dx * dx + dy * dy + dz * dz > radius_voxels * radius_voxels) continue;
					const Occupancy occupancy = occupancy_at(index + Eigen::Vector3i(dx, dy, dz));
					if (occupancy == Occupancy::Occupied) return occupancy;
					result = worse(result, occupancy);
				}
			}
		}
		return result;
	}
	/// The same for a ball of `radius` m around `p`: the radius is rounded up to whole voxels.
	Occupancy ball_occupancy(const Eigen::Vector3d& p, double radius) const {
		return ball_occupancy_at(index_of(p), static_cast<int>(std::ceil(radius / m_resolution)));
	}

	/// 0 (the unknown prior) for a voxel never observed.
	float log_odds_at(const Eigen::Vector3i& index) const { return log_odds(key_of(index)); }

	/// Number of observed voxels.
	std::size_t known_count() const { return m_voxels.size(); }
	std::size_t occupied_count() const {
		std::size_t count = 0;
		for (const auto& [key, value] : m_voxels) count += value > kOccupiedThreshold;
		return count;
	}

	/// Voxel keys: the grid index packed into 64 bits (21 bits per axis, +-1M voxels around 0).
	using Key = std::uint64_t;
	static Key key_of(const Eigen::Vector3i& index) {
		const auto pack = [](int v) { return static_cast<Key>(v + kOffset) & kMask; };
		return pack(index.x()) | pack(index.y()) << 21 | pack(index.z()) << 42;
	}
	static Eigen::Vector3i index_of_key(Key key) {
		const auto unpack = [](Key bits) { return static_cast<int>(bits & kMask) - kOffset; };
		return {unpack(key), unpack(key >> 21), unpack(key >> 42)};
	}

	float log_odds(Key key) const {
		const auto it = m_voxels.find(key);
		return it == m_voxels.end() ? 0.0f : it->second;
	}
	void set_log_odds(Key key, float value) { m_voxels[key] = value; }

	struct KeyHash {
		std::size_t operator()(Key key) const {
			key ^= key >> 33;
			key *= 0xff51afd7ed558ccdULL;
			key ^= key >> 33;
			return static_cast<std::size_t>(key);
		}
	};
	using Voxels = std::unordered_map<Key, float, KeyHash>;
	const Voxels& voxels() const { return m_voxels; }

private:
	static constexpr int kOffset = 1 << 20;
	static constexpr Key kMask = (Key{1} << 21) - 1;

	/// The Occupancy of an observed voxel with this log-odds.
	static Occupancy occupancy_of(float log_odds) { return log_odds > kOccupiedThreshold ? Occupancy::Occupied : Occupancy::Free; }

	/// Appends the changes a keyframe of the same resolution makes to the current contents. A
	/// keyframe holds every voxel once, and the mapper never forgets a voxel, so usually it holds
	/// every current voxel again; only when it does not are the missing ones looked for.
	void report_keyframe_changes(const Update& update, std::vector<VoxelChange>& changes) const {
		std::size_t held_again = 0;
		for (const LogOddsCell& cell : update.cells) {
			const Eigen::Vector3i index(cell.x, cell.y, cell.z);
			const auto it = m_voxels.find(key_of(index));
			const Occupancy before = it == m_voxels.end() ? Occupancy::Unknown : occupancy_of(it->second);
			if (it != m_voxels.end()) ++held_again;
			if (const Occupancy after = occupancy_of(cell.log_odds); after != before) changes.push_back({index, before, after});
		}
		if (held_again == m_voxels.size()) return;
		std::unordered_set<Key> held;
		held.reserve(update.cells.size());
		for (const LogOddsCell& cell : update.cells) held.insert(key_of({cell.x, cell.y, cell.z}));
		for (const auto& [key, value] : m_voxels) {
			if (!held.contains(key)) changes.push_back({index_of_key(key), occupancy_of(value), Occupancy::Unknown});
		}
	}

	double m_resolution = 0.25;
	Voxels m_voxels;
};

}
