#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

namespace path3d {

/// Tells whether the straight segment between two points is free.
template <class F>
concept SegmentCheck = std::predicate<const F&, const Eigen::Vector3d&, const Eigen::Vector3d&>;

/**
 * @brief A path shortened (straight lines between points that see each other), its corners
 * rounded over `corner_radius` where that is free, and sampled every `step` m. Positions along it
 * are arc lengths `s`.
 */
class SmoothedPath {
public:
	static constexpr double kMinLength = 1e-6;  ///< shorter counts as zero

	/// No path: only points() may be read.
	SmoothedPath() = default;

	/// `raw` needs two points more than kMinLength apart.
	template <SegmentCheck F>
	SmoothedPath(const std::vector<Eigen::Vector3d>& raw, const F& segment_free, double step, double corner_radius) {
		resample(rounded(shortcut(raw, segment_free), segment_free, step, corner_radius), step);
	}

	const std::vector<Eigen::Vector3d>& points() const {
		static const std::vector<Eigen::Vector3d> none;
		return m_points ? *m_points : none;
	}
	const std::shared_ptr<const std::vector<Eigen::Vector3d>>& shared_points() const { return m_points; }
	const std::vector<double>& arc_lengths() const { return m_s; }
	double length() const { return m_s.back(); }

	std::size_t index_at(double s) const { return locate(s).first; }

	/// Indices [first, last) of the points from the one at `from` up to arc length `to`.
	std::pair<std::size_t, std::size_t> range(double from, double to) const {
		return {index_at(from), static_cast<std::size_t>(std::upper_bound(m_s.begin(), m_s.end(), to) - m_s.begin())};
	}

	Eigen::Vector3d position_at(double s) const {
		const auto [i, f] = locate(s);
		return points()[i] + f * (points()[i + 1] - points()[i]);
	}

	Eigen::Vector3d tangent_at(double s) const {
		const std::size_t i = index_at(s);
		return (points()[i + 1] - points()[i]).normalized();
	}

	/// `fallback` where the path is (nearly) vertical.
	double heading_at(double s, double fallback) const {
		const Eigen::Vector3d t = tangent_at(s);
		return t.head<2>().norm() < kVertical ? fallback : std::atan2(t.y(), t.x());
	}

	/// `values` has one entry per point; linear in between.
	double interpolate(const std::vector<double>& values, double s) const {
		const auto [i, f] = locate(s);
		return values[i] + f * (values[i + 1] - values[i]);
	}

	/// The point nearest `p` with arc length in [from, to].
	double closest_s(const Eigen::Vector3d& p, double from, double to) const {
		double best_s = std::clamp(from, 0.0, length());
		double best = std::numeric_limits<double>::infinity();
		const auto [first, last] = range(from, to);
		for (std::size_t i = first; i < last; ++i) {
			if (m_s[i] < from) continue;
			const double d = (points()[i] - p).squaredNorm();
			if (d < best) {
				best = d;
				best_s = m_s[i];
			}
		}
		return best_s;
	}

private:
	static constexpr double kVertical = 0.3;  ///< a steeper tangent (less horizontal part) has no heading

	template <SegmentCheck F>
	static std::vector<Eigen::Vector3d> shortcut(const std::vector<Eigen::Vector3d>& points, const F& segment_free) {
		std::vector<Eigen::Vector3d> result{points.front()};
		std::size_t i = 0;
		while (i + 1 < points.size()) {
			std::size_t j = points.size() - 1;
			while (j > i + 1 && !segment_free(points[i], points[j])) --j;
			result.push_back(points[j]);
			i = j;
		}
		return result;
	}

	template <SegmentCheck F>
	static std::vector<Eigen::Vector3d> rounded(const std::vector<Eigen::Vector3d>& corners, const F& segment_free, double step,
	                                            double corner_radius) {
		std::vector<Eigen::Vector3d> curve{corners.front()};
		for (std::size_t i = 1; i + 1 < corners.size(); ++i) {
			const Eigen::Vector3d in = corners[i] - corners[i - 1];
			const Eigen::Vector3d out = corners[i + 1] - corners[i];
			const double cut = std::min({corner_radius, 0.5 * in.norm(), 0.5 * out.norm()});
			const Eigen::Vector3d a = corners[i] - in.normalized() * cut;
			const Eigen::Vector3d b = corners[i] + out.normalized() * cut;
			const int n = std::max(2, static_cast<int>(std::ceil(2.0 * cut / step)));
			std::vector<Eigen::Vector3d> arc;
			for (int k = 0; k <= n; ++k) {
				const double t = static_cast<double>(k) / n;
				arc.push_back((1.0 - t) * (1.0 - t) * a + 2.0 * (1.0 - t) * t * corners[i] + t * t * b);
			}
			bool free = segment_free(curve.back(), arc.front());
			for (std::size_t k = 0; free && k + 1 < arc.size(); ++k) free = segment_free(arc[k], arc[k + 1]);
			if (free) {
				curve.insert(curve.end(), arc.begin(), arc.end());
			} else {
				curve.push_back(corners[i]);
			}
		}
		curve.push_back(corners.back());
		return curve;
	}

	void resample(const std::vector<Eigen::Vector3d>& polyline, double step) {
		std::vector<Eigen::Vector3d> points;
		std::vector<double> s;
		double total = 0.0;
		double next = 0.0;
		for (std::size_t i = 0; i + 1 < polyline.size(); ++i) {
			const Eigen::Vector3d d = polyline[i + 1] - polyline[i];
			const double length = d.norm();
			if (length < kMinLength) continue;
			while (next <= total + length) {
				points.push_back(polyline[i] + d * ((next - total) / length));
				s.push_back(next);
				next += step;
			}
			total += length;
		}
		if (s.empty() || total - s.back() > kMinLength) {
			points.push_back(polyline.back());
			s.push_back(total);
		}
		m_points = std::make_shared<const std::vector<Eigen::Vector3d>>(std::move(points));
		m_s = std::move(s);
	}

	std::pair<std::size_t, double> locate(double s) const {
		const auto after = std::upper_bound(m_s.begin(), m_s.end(), s);
		const std::size_t i = std::min(after == m_s.begin() ? 0 : static_cast<std::size_t>(after - m_s.begin()) - 1, m_s.size() - 2);
		return {i, std::clamp((s - m_s[i]) / (m_s[i + 1] - m_s[i]), 0.0, 1.0)};
	}

	std::shared_ptr<const std::vector<Eigen::Vector3d>> m_points;  ///< null before the first path
	std::vector<double> m_s;
};

}  // namespace path3d
