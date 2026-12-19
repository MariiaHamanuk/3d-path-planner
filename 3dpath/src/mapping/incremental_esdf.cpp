#include "mapping/incremental_esdf.hpp"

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

void IncrementalEsdf::set_occupied(Key key, bool occupied) { m_pending[key] = occupied; }

float IncrementalEsdf::distance(Key key) const {
	const auto it = m_signed.find(key);
	if (it != m_signed.end()) return it->second;
	return static_cast<float>(occupied(key) ? -m_max_distance : m_max_distance);
}

std::vector<IncrementalEsdf::Key> IncrementalEsdf::take_changes() {
	std::vector<Key> changes(m_changes.begin(), m_changes.end());
	m_changes.clear();
	return changes;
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

void IncrementalEsdf::set_cell(Field field, Key key, Cell cell) {
	m_cells[field][key] = cell;
	m_touched.insert(key);
}

void IncrementalEsdf::erase_cell(Field field, Key key) {
	if (m_cells[field].erase(key) > 0) m_touched.insert(key);
}

void IncrementalEsdf::update() {
	std::vector<Key> flipped;
	for (const auto& [key, now_occupied] : m_pending) {
		if (now_occupied == occupied(key)) continue;
		if (now_occupied) {
			m_occupied.insert(key);
		} else {
			m_occupied.erase(key);
		}
		flipped.push_back(key);
		m_touched.insert(key);
	}
	m_pending.clear();

	update_field(Outside, flipped);
	update_field(Inside, flipped);

	for (const Key key : m_touched) {
		const bool is_occupied = occupied(key);
		float value = static_cast<float>(is_occupied ? -m_max_distance : m_max_distance);
		const Cells& cells = m_cells[is_occupied ? Inside : Outside];
		if (const auto it = cells.find(key); it != cells.end()) value = is_occupied ? -it->second.distance : it->second.distance;

		const auto old = m_signed.find(key);
		const float old_value = old != m_signed.end() ? old->second : static_cast<float>(m_max_distance);
		if (value == old_value) continue;
		if (value == static_cast<float>(m_max_distance)) {
			m_signed.erase(key);
		} else {
			m_signed[key] = value;
		}
		m_changes.insert(key);
	}
	m_touched.clear();
}

void IncrementalEsdf::update_field(Field field, const std::vector<Key>& flipped) {
	std::deque<Key> queue;
	KeySet removed;  // keys that stopped being sites
	std::vector<Key> refill_keys;
	for (const Key key : flipped) {
		if (is_site(field, key)) {
			erase_cell(field, key);  // a site needs no cell
			queue.push_back(key);
		} else {
			removed.insert(key);
			refill_keys.push_back(key);  // it may get a cell of its own now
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
	if (is_site(field, key) || (field == Inside && !occupied(key))) return false;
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
			if (is_site(field, neighbour) || (field == Inside && !occupied(neighbour))) continue;
			const float d = distance_between(neighbour, site);
			if (d > m_max_distance || d >= field_distance(field, neighbour)) continue;
			set_cell(field, neighbour, {d, site});
			queue.push_back(neighbour);
		}
	}
}

}
