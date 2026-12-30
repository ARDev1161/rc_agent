#ifndef RC_AGENT_PATH_DOWNSAMPLE_H
#define RC_AGENT_PATH_DOWNSAMPLE_H

#include <cmath>
#include <cstddef>
#include <vector>

namespace rc::map {

struct PathPoint {
    double x{0.0};
    double y{0.0};
};

/**
 * @brief Thin a navigation path for the operator link.
 *
 * Keeps the first point, then every point at least @p spacing metres from
 * the last kept one, and always the last point (the goal end). If more than
 * @p max_points remain, an even stride is applied, still keeping both ends.
 * Non-finite points are dropped. A Nav2 plan of ~1200 poses at 0.05 m
 * becomes a few hundred points.
 */
inline std::vector<PathPoint> downsamplePath(const std::vector<PathPoint> &in,
                                             double spacing, std::size_t max_points)
{
    std::vector<PathPoint> finite;
    finite.reserve(in.size());
    for (const auto &p : in) {
        if (std::isfinite(p.x) && std::isfinite(p.y)) finite.push_back(p);
    }
    if (finite.size() <= 2) return finite;

    std::vector<PathPoint> kept;
    kept.reserve(finite.size());
    kept.push_back(finite.front());
    // Tolerance: poses at exactly `spacing` must not be skipped to 2x spacing.
    const double min_d2 = spacing > 0.0 ? spacing * spacing * (1.0 - 1e-6) : 0.0;
    for (std::size_t i = 1; i + 1 < finite.size(); ++i) {
        const double dx = finite[i].x - kept.back().x;
        const double dy = finite[i].y - kept.back().y;
        if (dx * dx + dy * dy >= min_d2) kept.push_back(finite[i]);
    }
    kept.push_back(finite.back());

    if (max_points < 2) max_points = 2;
    if (kept.size() <= max_points) return kept;

    std::vector<PathPoint> capped;
    capped.reserve(max_points);
    const double step = static_cast<double>(kept.size() - 1) / static_cast<double>(max_points - 1);
    for (std::size_t i = 0; i < max_points; ++i) {
        capped.push_back(kept[static_cast<std::size_t>(std::lround(step * static_cast<double>(i)))]);
    }
    capped.back() = kept.back();
    return capped;
}

} // namespace rc::map

#endif // RC_AGENT_PATH_DOWNSAMPLE_H
