#pragma once

#include "core/config.hpp"
#include "mapping/esdf_grid_map.hpp"
#include "mapping/incremental_esdf.hpp"
#include "mapping/log_odds_mapper.hpp"
#include "mapping/mapper.hpp"

#include <cstdint>
#include <optional>

namespace path3d {

/**
 * @brief Builds an EsdfGridMap: a LogOddsMapper does the occupancy, an IncrementalEsdf keeps the
 * distances to obstacles and to unknown space. The distances are brought up to date in make_update(), for all the occupancy changes
 * since the previous call, so the work is done once per published update and not per frame.
 * Not thread-safe: call from one thread.
 */
class EsdfMapper : public Mapper<EsdfGridMap> {
public:
	explicit EsdfMapper(const EsdfMapperConfig& config = {});

	void integrate(const SensorFrame& frame) override { m_log_odds.integrate(frame); }
	std::uint64_t version() const override { return m_log_odds.version(); }
	std::optional<Update> make_update(bool keyframe) override;

	/// The working occupancy grid and distance field (do not hand them to other threads).
	const LogOddsGridMap& occupancy_grid() const { return m_log_odds.map(); }
	const IncrementalEsdf& esdf() const { return m_esdf; }

private:
	EsdfMapperConfig m_config;
	LogOddsMapper m_log_odds;
	IncrementalEsdf m_esdf;
	std::uint64_t m_sent_version = 0;
};

}
