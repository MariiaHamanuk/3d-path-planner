#include "mapping/incremental_esdf.hpp"

#include <algorithm>
#include <limits>

namespace path3d {

IncrementalEsdf::IncrementalEsdf(double resolution, double max_distance)
    : m_resolution(resolution), m_max_distance(max_distance) {
	std::size_t i = 0;
	for (int dx = -1; dx <= 1; ++dx) {
		for (int dy = -1; dy <= 1; ++dy) {
			for (int dz = -1; dz <= 1; ++dz) {
				if (dx != 0 || dy != 0 || dz != 0) m_neighbours[i++] = Eigen::Vector3i(dx, dy, dz);
			}
		}
	}
}

void IncrementalEsdf::set_state(Key key, Occupancy state) { m_pending[key] = state; }

Occupancy IncrementalEsdf::state(Key key) const {
	const auto it = m_voxels.find(key);
	if (it == m_voxels.end()) return Occupancy::Unknown;
	return it->second ? Occupancy::Occupied : Occupancy::Free;
}

EsdfDistances IncrementalEsdf::defaults(Occupancy state) const {
	const float far = static_cast<float>(m_max_distance);
	return {state == Occupancy::Occupied ? -far : far, state == Occupancy::Unknown ? 0.0f : far};
}

float IncrementalEsdf::distance(Key key) const {
	const auto it = m_stored.find(key);
	return it != m_stored.end() ? it->second.distance : defaults(state(key)).distance;
}

float IncrementalEsdf::unknown_distance(Key key) const {
	const auto it = m_stored.find(key);
	return it != m_stored.end() ? it->second.unknown_distance : defaults(state(key)).unknown_distance;
}

std::vector<IncrementalEsdf::Key> IncrementalEsdf::take_changes() {
	std::vector<Key> changes(m_changes.begin(), m_changes.end());
	m_changes.clear();
	return changes;
}

bool IncrementalEsdf::is_site_state(Field field, Occupancy state) {
	switch (field) {
	case Occupied: return state == Occupancy::Occupied;
	case NotOccupied: return state != Occupancy::Occupied;
	case Unobserved: return state == Occupancy::Unknown;
	}
	return false;
}

bool IncrementalEsdf::site_of(Field field, Key key, Key& site) const {
	if (is_site(field, key)) {
		site = key;
		return true;
	}
	const auto it = m_cells[field].find(key);
	if (it == m_cells[field].end()) return false;
	site = it->second.site;
	return true;
}

float IncrementalEsdf::distance_between(Key a, Key b) const {
	const Eigen::Vector3i offset = LogOddsGridMap::index_of_key(a) - LogOddsGridMap::index_of_key(b);
	return static_cast<float>(offset.cast<double>().norm() * m_resolution);
}

float IncrementalEsdf::field_distance(Field field, Key key) const {
	if (is_site(field, key)) return 0.0f;
	const auto it = m_cells[field].find(key);
	return it == m_cells[field].end() ? std::numeric_limits<float>::infinity() : it->second.distance;
}

EsdfDistances IncrementalEsdf::compute(Key key) const {
	const float far = static_cast<float>(m_max_distance);
	const float outside = std::min(field_distance(Occupied, key), far);
	const float inside = std::min(field_distance(NotOccupied, key), far);
	return {state(key) == Occupancy::Occupied ? -inside : outside, std::min(field_distance(Unobserved, key), far)};
}

void IncrementalEsdf::set_cell(Field field, Key key, Cell cell) {
	m_cells[field][key] = cell;
	m_touched.insert(key);
}

void IncrementalEsdf::erase_cell(Field field, Key key) {
	if (m_cells[field].erase(key) > 0) m_touched.insert(key);
}

void IncrementalEsdf::update() {
	std::vector<Flip> flips;
	for (const auto& [key, to] : m_pending) {
		const Occupancy from = state(key);
		if (from == to) continue;
		if (to == Occupancy::Unknown) {
			m_voxels.erase(key);
		} else {
			m_voxels[key] = to == Occupancy::Occupied;
		}
		flips.push_back({key, from, to});
		m_touched.insert(key);
	}
	m_pending.clear();

	update_field(Occupied, flips);
	update_field(NotOccupied, flips);
	update_field(Unobserved, flips);

	KeySet flipped;
	for (const Flip& flip : flips) flipped.insert(flip.key);
	for (const Key key : m_touched) {
		const EsdfDistances fallback = defaults(state(key));
		const auto stored = m_stored.find(key);
		// Only a voxel that did not flip can be compared with what it had: the fallback of a
		// flipped one has changed. Those are always reported.
		const EsdfDistances before = stored != m_stored.end() ? stored->second : fallback;
		const EsdfDistances now = compute(key);
		if (now == fallback) {
			m_stored.erase(key);
		} else {
			m_stored[key] = now;
		}
		if (flipped.contains(key) || now != before) m_changes.insert(key);
	}
	m_touched.clear();
}

void IncrementalEsdf::update_field(Field field, const std::vector<Flip>& flips) {
	std::deque<Key> queue;
	KeySet removed;  // keys that stopped being sites
	std::vector<Key> refill_keys;
	for (const Flip& flip : flips) {
		const bool was_site = is_site_state(field, flip.from);
		const bool is_site_now = is_site_state(field, flip.to);
		if (was_site == is_site_now) continue;
		if (is_site_now) {
			erase_cell(field, flip.key);  // a site needs no cell
			queue.push_back(flip.key);
		} else {
			removed.insert(flip.key);
			refill_keys.push_back(flip.key);  // it may get a cell of its own now
		}
	}

	// Clear every voxel whose closest site is gone, spreading from the removed sites.
	std::deque<Key> clear(refill_keys.begin(), refill_keys.end());
	while (!clear.empty()) {
		const Key key = clear.front();
		clear.pop_front();
		const Eigen::Vector3i index = LogOddsGridMap::index_of_key(key);
		for (const Eigen::Vector3i& offset : m_neighbours) {
			const Key neighbour = LogOddsGridMap::key_of(index + offset);
			const auto it = m_cells[field].find(neighbour);
			if (it == m_cells[field].end() || !removed.contains(it->second.site)) continue;
			erase_cell(field, neighbour);
			refill_keys.push_back(neighbour);
			clear.push_back(neighbour);
		}
	}

	for (const Key key : refill_keys) {
		if (refill(field, key)) queue.push_back(key);
	}
	propagate(field, queue);
}

bool IncrementalEsdf::refill(Field field, Key key) {
	if (is_site(field, key)) return false;
	const Eigen::Vector3i index = LogOddsGridMap::index_of_key(key);
	float best = std::numeric_limits<float>::infinity();
	Key best_site = 0;
	for (const Eigen::Vector3i& offset : m_neighbours) {
		Key site;
		if (!site_of(field, LogOddsGridMap::key_of(index + offset), site)) continue;
		const float d = distance_between(key, site);
		if (d < best) {
			best = d;
			best_site = site;
		}
	}
	if (best > m_max_distance) return false;
	set_cell(field, key, {best, best_site});
	return true;
}

void IncrementalEsdf::propagate(Field field, std::deque<Key>& queue) {
	while (!queue.empty()) {
		const Key key = queue.front();
		queue.pop_front();
		Key site;
		if (!site_of(field, key, site)) continue;
		const Eigen::Vector3i index = LogOddsGridMap::index_of_key(key);
		for (const Eigen::Vector3i& offset : m_neighbours) {
			const Key neighbour = LogOddsGridMap::key_of(index + offset);
			if (is_site(field, neighbour)) continue;
			const float d = distance_between(neighbour, site);
			if (d > m_max_distance || d >= field_distance(field, neighbour)) continue;
			set_cell(field, neighbour, {d, site});
			queue.push_back(neighbour);
		}
	}
}

}
