#include "mapping/esdf_mapper.hpp"

namespace path3d {

EsdfMapper::EsdfMapper(const EsdfMapperConfig& config)
    : m_config(config), m_log_odds(config.log_odds), m_esdf(config.log_odds.resolution, config.max_distance) {}

std::optional<EsdfMapper::Update> EsdfMapper::make_update(bool keyframe) {
	std::optional<LogOddsUpdate> diff = m_log_odds.make_update(false);
	if (diff) {
		for (const LogOddsCell& cell : diff->cells) {
			m_esdf.set_occupied(LogOddsGridMap::key_of({cell.x, cell.y, cell.z}), cell.log_odds > LogOddsGridMap::kOccupiedThreshold);
		}
		m_esdf.update();
	}
	if (!keyframe && !diff) return std::nullopt;

	Update update;
	update.stamp = m_log_odds.map().stamp;
	update.from_version = m_sent_version;
	update.to_version = version();
	update.keyframe = keyframe;
	update.max_distance = m_config.max_distance;
	const auto add_cell = [&](IncrementalEsdf::Key key, float distance) {
		const Eigen::Vector3i index = LogOddsGridMap::index_of_key(key);
		update.distances.push_back({index.x(), index.y(), index.z(), distance});
	};
	if (keyframe) {
		update.occupancy = *m_log_odds.make_update(true);
		m_esdf.take_changes();
		update.distances.reserve(m_esdf.distances().size());
		for (const auto& [key, distance] : m_esdf.distances()) add_cell(key, distance);
	} else {
		update.occupancy = std::move(*diff);
		const std::vector<IncrementalEsdf::Key> changes = m_esdf.take_changes();
		update.distances.reserve(changes.size());
		for (const IncrementalEsdf::Key key : changes) add_cell(key, m_esdf.distance(key));
	}
	m_sent_version = version();
	return update;
}

}
