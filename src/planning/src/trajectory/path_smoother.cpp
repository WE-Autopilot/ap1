#include "ap1/planning/trajectory/path_smoother.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "ap1/planning/trajectory/geometry_2d.hpp"

namespace ap1::planning::trajectory
{

namespace
{

constexpr double kHalfPi = 1.57079632679489661923;
constexpr double kEgoPrependThresholdM = 1e-3;
constexpr double kTangentNormSqEps = 1e-12;
constexpr double kParamEndSnapEps = 1e-6;

bool isFinitePoint(const Point2D& p)
{
    return std::isfinite(p.x) && std::isfinite(p.y);
}

bool isFinitePose(const Pose2D& p)
{
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);
}

double distance2D(const Point2D& a, const Point2D& b)
{
    return std::hypot(b.x - a.x, b.y - a.y);
}

SmoothedPath makeFailure(const char* reason)
{
    SmoothedPath out;
    out.valid = false;
    out.is_stationary = false;
    out.failure_reason = reason;
    return out;
}

SmoothedPath makeStationary(const Pose2D& ego_odom)
{
    SmoothedPath out;
    out.valid = true;
    out.is_stationary = true;
    out.samples.push_back(
        PathSample{0.0, ego_odom.x, ego_odom.y, normalizeAngle(ego_odom.yaw), 0.0});
    out.total_length_m = 0.0;
    out.max_abs_curvature = 0.0;
    return out;
}

/// 1D C^2 cubic spline with clamped start derivative f'(s_0) = start_deriv
/// and natural end condition f''(s_n) = 0, solved in O(N) via the Thomas algorithm.
struct CubicSpline1D
{
    std::vector<double> a;
    std::vector<double> b;
    std::vector<double> c;
    std::vector<double> d;

    void evaluate(std::size_t seg, double tau, double& val, double& d1, double& d2) const
    {
        const double ai = a[seg];
        const double bi = b[seg];
        const double ci = c[seg];
        const double di = d[seg];
        val = ai + tau * (bi + tau * (ci + tau * di));
        d1 = bi + tau * (2.0 * ci + 3.0 * tau * di);
        d2 = 2.0 * ci + 6.0 * tau * di;
    }
};

CubicSpline1D fitClampedStartNaturalEndSpline(
    const std::vector<double>& s_knots,
    const std::vector<double>& y_knots,
    double start_deriv)
{
    const std::size_t n = s_knots.size() - 1;  // number of segments >= 1

    std::vector<double> h(n, 0.0);
    std::vector<double> delta(n, 0.0);
    for (std::size_t i = 0; i < n; ++i)
    {
        h[i] = s_knots[i + 1] - s_knots[i];
        delta[i] = (y_knots[i + 1] - y_knots[i]) / h[i];
    }

    // Solve strictly diagonally dominant n x n tridiagonal system for c[0..n-1]
    // with c[n] = 0 (natural end condition):
    //   Row 0:          2*h[0]*c[0] + h[0]*c[1] = 3*(delta[0] - start_deriv)
    //   Row i (1..n-1): h[i-1]*c[i-1] + 2*(h[i-1]+h[i])*c[i] + h[i]*c[i+1]
    //                   = 3*(delta[i] - delta[i-1])
    std::vector<double> c_prime(n, 0.0);
    std::vector<double> d_prime(n, 0.0);

    const double diag0 = 2.0 * h[0];
    const double rhs0 = 3.0 * (delta[0] - start_deriv);
    c_prime[0] = (n > 1) ? (h[0] / diag0) : 0.0;
    d_prime[0] = rhs0 / diag0;

    for (std::size_t i = 1; i < n; ++i)
    {
        const double lower_i = h[i - 1];
        const double diag_i = 2.0 * (h[i - 1] + h[i]);
        const double upper_i = h[i];
        const double rhs_i = 3.0 * (delta[i] - delta[i - 1]);

        const double denom = diag_i - lower_i * c_prime[i - 1];
        c_prime[i] = (i + 1 < n) ? (upper_i / denom) : 0.0;
        d_prime[i] = (rhs_i - lower_i * d_prime[i - 1]) / denom;
    }

    std::vector<double> c_all(n + 1, 0.0);  // c_all[n] = 0.0
    c_all[n - 1] = d_prime[n - 1];
    for (std::size_t i = n - 1; i-- > 0;)
    {
        c_all[i] = d_prime[i] - c_prime[i] * c_all[i + 1];
    }

    CubicSpline1D spline;
    spline.a.resize(n);
    spline.b.resize(n);
    spline.c.resize(n);
    spline.d.resize(n);

    for (std::size_t i = 0; i < n; ++i)
    {
        spline.a[i] = y_knots[i];
        spline.c[i] = c_all[i];
        spline.d[i] = (c_all[i + 1] - c_all[i]) / (3.0 * h[i]);
        spline.b[i] = delta[i] - (h[i] / 3.0) * (2.0 * c_all[i] + c_all[i + 1]);
    }
    return spline;
}

bool isReversingBehindEgo(
    const Pose2D& ego_odom,
    const std::vector<Point2D>& raw_points_odom,
    double min_path_length_m)
{
    if (raw_points_odom.empty())
    {
        return false;
    }

    const Point2D ego_pt{ego_odom.x, ego_odom.y};
    double raw_arc_len = distance2D(ego_pt, raw_points_odom.front());
    for (std::size_t i = 1; i < raw_points_odom.size(); ++i)
    {
        raw_arc_len += distance2D(raw_points_odom[i - 1], raw_points_odom[i]);
    }

    if (raw_arc_len < min_path_length_m)
    {
        return false;
    }

    // Determine dominant travel direction of the raw sequence:
    // if raw points span a non-trivial chord, use first -> last; otherwise ego -> first.
    const Point2D& p_first = raw_points_odom.front();
    const Point2D& p_last = raw_points_odom.back();
    double dx = p_last.x - p_first.x;
    double dy = p_last.y - p_first.y;
    if (std::hypot(dx, dy) < kEgoPrependThresholdM)
    {
        dx = p_first.x - ego_odom.x;
        dy = p_first.y - ego_odom.y;
    }
    if (std::hypot(dx, dy) < kEgoPrependThresholdM)
    {
        return false;
    }

    const double dir_yaw = std::atan2(dy, dx);
    return std::abs(normalizeAngle(dir_yaw - ego_odom.yaw)) > kHalfPi;
}

}  // namespace

PathSmoother::PathSmoother(const TrajectoryConfig& config)
    : config_(config)
{
    config_.validate();
}

SmoothedPath PathSmoother::smooth(
    const Pose2D& ego_odom,
    const std::vector<Point2D>& raw_points_odom) const
{
    // 1. Validate finiteness of ego pose and all raw waypoints.
    if (!isFinitePose(ego_odom))
    {
        return makeFailure("non_finite");
    }
    for (const auto& pt : raw_points_odom)
    {
        if (!isFinitePoint(pt))
        {
            return makeFailure("non_finite");
        }
    }

    if (raw_points_odom.empty())
    {
        return makeStationary(ego_odom);
    }

    // 2. Trim leading points behind ego_odom in odom frame.
    const double hx = std::cos(ego_odom.yaw);
    const double hy = std::sin(ego_odom.yaw);

    std::size_t first_forward_idx = 0;
    while (first_forward_idx < raw_points_odom.size())
    {
        const Point2D& pt = raw_points_odom[first_forward_idx];
        const double forward_proj =
            (pt.x - ego_odom.x) * hx + (pt.y - ego_odom.y) * hy;
        if (forward_proj >= config_.behind_ego_trim_m)
        {
            break;
        }
        ++first_forward_idx;
    }

    if (first_forward_idx >= raw_points_odom.size())
    {
        if (isReversingBehindEgo(ego_odom, raw_points_odom, config_.min_path_length_m))
        {
            return makeFailure("reversing_start");
        }
        return makeStationary(ego_odom);
    }

    // 3. Deduplicate consecutive remaining points closer than min_point_spacing_m.
    std::vector<Point2D> dedup;
    dedup.reserve(raw_points_odom.size() - first_forward_idx);
    dedup.push_back(raw_points_odom[first_forward_idx]);
    for (std::size_t i = first_forward_idx + 1; i < raw_points_odom.size(); ++i)
    {
        if (distance2D(dedup.back(), raw_points_odom[i]) >= config_.min_point_spacing_m)
        {
            dedup.push_back(raw_points_odom[i]);
        }
    }

    // 4. Check remaining forward arc length from ego_odom.
    const Point2D ego_pt{ego_odom.x, ego_odom.y};
    double forward_arc_length = distance2D(ego_pt, dedup.front());
    for (std::size_t i = 1; i < dedup.size(); ++i)
    {
        forward_arc_length += distance2D(dedup[i - 1], dedup[i]);
    }

    if (forward_arc_length < config_.min_path_length_m)
    {
        return makeStationary(ego_odom);
    }

    // 5. Prepend ego_odom (if first remaining point is >= 1e-3 m away).
    //    When ego has a lateral tracking offset from the candidate path (e.g.
    //    mid-turn or during off-route rejoin), skip leading knots that are too
    //    close longitudinally to bridge without an artificial G1 curvature spike.
    const double dx0 = dedup[0].x - ego_odom.x;
    const double dy0 = dedup[0].y - ego_odom.y;
    const double initial_lat = std::abs(-dx0 * hy + dy0 * hx);
    const double min_rejoin_fwd =
        (initial_lat > 0.08) ? std::min(10.0, std::max(1.2, 3.5 * initial_lat)) : 0.0;
    std::size_t rejoin_idx = 0;
    while (rejoin_idx + 2 < dedup.size())
    {
        const double dx = dedup[rejoin_idx].x - ego_odom.x;
        const double dy = dedup[rejoin_idx].y - ego_odom.y;
        const double fwd = dx * hx + dy * hy;
        if (fwd < min_rejoin_fwd)
        {
            ++rejoin_idx;
        }
        else
        {
            break;
        }
    }

    std::vector<Point2D> knots;
    knots.reserve(dedup.size() - rejoin_idx + 1);
    if (distance2D(ego_pt, dedup[rejoin_idx]) >= kEgoPrependThresholdM)
    {
        knots.push_back(ego_pt);
        knots.insert(knots.end(), dedup.begin() + static_cast<std::ptrdiff_t>(rejoin_idx), dedup.end());
    }
    else
    {
        knots.assign(dedup.begin() + static_cast<std::ptrdiff_t>(rejoin_idx), dedup.end());
        knots.front() = ego_pt;
    }

    if (knots.size() < 2)
    {
        return makeStationary(ego_odom);
    }

    const double first_dx = knots[1].x - knots[0].x;
    const double first_dy = knots[1].y - knots[0].y;
    const double first_seg_yaw = std::atan2(first_dy, first_dx);
    if (std::abs(normalizeAngle(first_seg_yaw - ego_odom.yaw)) > kHalfPi)
    {
        return makeFailure("reversing_start");
    }

    // 6. Parameterize by cumulative chord length and solve clamped-start,
    //    natural-end C^2 cubic splines for x(s) and y(s).
    const std::size_t num_knots = knots.size();
    std::vector<double> s_knots(num_knots, 0.0);
    std::vector<double> x_knots(num_knots, 0.0);
    std::vector<double> y_knots(num_knots, 0.0);

    x_knots[0] = knots[0].x;
    y_knots[0] = knots[0].y;
    for (std::size_t i = 1; i < num_knots; ++i)
    {
        s_knots[i] = s_knots[i - 1] + distance2D(knots[i - 1], knots[i]);
        x_knots[i] = knots[i].x;
        y_knots[i] = knots[i].y;
    }

    const double s_total = s_knots.back();
    if (s_total < config_.min_path_length_m)
    {
        return makeStationary(ego_odom);
    }

    const CubicSpline1D spline_x = fitClampedStartNaturalEndSpline(s_knots, x_knots, hx);
    const CubicSpline1D spline_y = fitClampedStartNaturalEndSpline(s_knots, y_knots, hy);

    // 7. Uniformly resample along chord parameter s, computing exact analytical
    //    heading and signed curvature, and accumulate true arc length.
    const double ds = config_.spline_sample_spacing_m;
    std::vector<double> sample_params;
    sample_params.reserve(static_cast<std::size_t>(std::ceil(s_total / ds)) + 2);
    for (std::size_t k = 0;; ++k)
    {
        const double u = static_cast<double>(k) * ds;
        if (u >= s_total - kParamEndSnapEps)
        {
            break;
        }
        sample_params.push_back(u);
    }
    sample_params.push_back(s_total);

    SmoothedPath result;
    result.samples.reserve(sample_params.size());

    std::size_t seg = 0;
    const std::size_t last_seg = num_knots - 2;
    double cumulative_arc_length = 0.0;
    double max_abs_curvature = 0.0;

    for (std::size_t k = 0; k < sample_params.size(); ++k)
    {
        const double u = sample_params[k];
        while (seg < last_seg && u > s_knots[seg + 1])
        {
            ++seg;
        }
        const double tau = std::clamp(u - s_knots[seg], 0.0, s_knots[seg + 1] - s_knots[seg]);

        double x = 0.0;
        double dx = 0.0;
        double ddx = 0.0;
        double y = 0.0;
        double dy = 0.0;
        double ddy = 0.0;
        spline_x.evaluate(seg, tau, x, dx, ddx);
        spline_y.evaluate(seg, tau, y, dy, ddy);

        const double speed_sq = dx * dx + dy * dy;
        double yaw = 0.0;
        double curvature = 0.0;
        if (speed_sq > kTangentNormSqEps)
        {
            yaw = normalizeAngle(std::atan2(dy, dx));
            const double denom = speed_sq * std::sqrt(speed_sq);
            curvature = (dx * ddy - dy * ddx) / denom;
        }
        else
        {
            yaw = result.samples.empty()
                ? normalizeAngle(ego_odom.yaw)
                : result.samples.back().yaw;
            curvature = 0.0;
        }

        if (!std::isfinite(x) || !std::isfinite(y) ||
            !std::isfinite(yaw) || !std::isfinite(curvature))
        {
            return makeFailure("non_finite");
        }

        if (k > 0)
        {
            const PathSample& prev = result.samples.back();
            cumulative_arc_length += std::hypot(x - prev.x, y - prev.y);
        }

        max_abs_curvature = std::max(max_abs_curvature, std::abs(curvature));
        result.samples.push_back(PathSample{cumulative_arc_length, x, y, yaw, curvature});
    }

    result.valid = true;
    result.is_stationary = false;
    result.total_length_m = result.samples.back().s;
    result.max_abs_curvature = max_abs_curvature;
    return result;
}

}  // namespace ap1::planning::trajectory
