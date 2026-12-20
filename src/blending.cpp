// SPDX-License-Identifier: MIT
#include "blending.hpp"

#include <vegam/geometric_path/piecewise_poly_path.hpp>
#include <vegam/geometric_path/smoothing.hpp>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace vegam_moveit::detail {
namespace {
bool hasBlendedCorner(const vegam::PiecewisePolyPath& path) {
  for (std::size_t k = 0; k < path.numSegments(); ++k) {
    if (isBlendPiece(path, k)) return true;
  }
  return false;
}

double pointToSegmentLinf(const vegam::Vector& p, const vegam::Vector& a, const vegam::Vector& b) {
  const vegam::Vector d = b - a;
  const double len2 = d.squaredNorm();
  const double t = len2 > 0.0 ? std::clamp((p - a).dot(d) / len2, 0.0, 1.0) : 0.0;
  return (p - (a + t * d)).cwiseAbs().maxCoeff();
}

/// See CandidatePath::deviates_from_input.
bool pathDeviatesFromPolyline(const vegam::PiecewisePolyPath& path, const vegam::Vectors& points) {
  if (hasBlendedCorner(path)) return true;

  // Every input waypoint kept: compare each one with the path at its own path parameter.
  const auto& wp_pos = path.waypointPositions();
  if (static_cast<std::size_t>(wp_pos.size()) == points.size()) {
    for (std::size_t i = 0; i < points.size(); ++i) {
      const vegam::Vector q = path.evalSingle(wp_pos[toIndex(i)], 0);
      if ((q - points[i]).cwiseAbs().maxCoeff() > kPositionTolerance) return true;
    }
    return false;
  }

  // Some waypoints were collapsed: each must still lie on the straight polyline between breaks.
  const vegam::Vectors break_q = path.eval(toVector(path.breakpoints()), 0);
  for (const auto& p : points) {
    double best = kInf;
    for (std::size_t k = 0; k + 1 < break_q.size() && best > kPositionTolerance; ++k) {
      best = std::min(best, pointToSegmentLinf(p, break_q[k], break_q[k + 1]));
    }
    if (best > kPositionTolerance) return true;
  }
  return false;
}

template <typename BoundedOptions>
void setPositionBounds(BoundedOptions& opts, const EffectiveLimits& lim) {
  if (!lim.any_pos_bound) return;
  opts.lower_bound = lim.pos_lo;
  opts.upper_bound = lim.pos_hi;
}
}  // namespace

bool isBlendPiece(const vegam::PiecewisePolyPath& path, std::size_t piece) {
  // Straight pieces are linear in s; a blend piece has nonzero higher-order coefficients.
  const int degree = path.degree();
  if (degree < 2) return false;
  return path.segmentCoefficients(piece).topRows(degree - 1).cwiseAbs().maxCoeff() > 0.0;
}

CandidatePath buildCandidatePath(const vegam::Vectors& points, const EffectiveLimits& lim,
                                 const BlendTolerances& tol, std::int64_t retries) {
  CandidatePath candidate;
  try {
    vegam::BlendedWaypointsOptions blend_opts;
    blend_opts.collinear_tolerance = std::min(tol.collinear, tol.blend);
    setPositionBounds(blend_opts, lim);
    candidate.path = vegam::PiecewisePolyPath::blendedWaypoints(points, tol.blend, blend_opts);
  } catch (const std::invalid_argument& e) {
    if (retries == 0) throw;
    throw std::runtime_error("Blended path still in collision after " + std::to_string(retries) +
                             " retries (" + e.what() + ")");
  }
  candidate.deviates_from_input = pathDeviatesFromPolyline(*candidate.path, points);

  if (tol.smooth > 0.0 && hasBlendedCorner(*candidate.path)) {
    vegam::PathSmoothingOptions smooth_opts;
    setPositionBounds(smooth_opts, lim);
    auto smoothed = std::dynamic_pointer_cast<vegam::PiecewisePolyPath>(
        vegam::smoothPath(candidate.path, tol.smooth, vegam::Vector(), smooth_opts));
    if (!smoothed) throw std::runtime_error("vegam::smoothPath did not return a PiecewisePolyPath");
    candidate.path = std::move(smoothed);
    candidate.deviates_from_input =
        candidate.deviates_from_input || pathDeviatesFromPolyline(*candidate.path, points);
  }
  return candidate;
}
}  // namespace vegam_moveit::detail
