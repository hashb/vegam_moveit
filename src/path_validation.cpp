// SPDX-License-Identifier: MIT
#include "path_validation.hpp"

#include "blending.hpp"

#include <vegam/geometric_path/piecewise_poly_path.hpp>

#include <algorithm>
#include <cmath>
#include <queue>
#include <utility>
#include <vector>

namespace vegam_moveit::detail {
namespace {
/// Upper bound on the weighted L1 norm of a monotone tangent between v0 and v1.
double weightedTangentNorm(const GroupLayout& layout, const vegam::Vector& v0,
                           const vegam::Vector& v1) {
  auto peak = [&](std::size_t i) {
    return std::max(std::abs(v0[toIndex(i)]), std::abs(v1[toIndex(i)]));
  };
  double sum = 0.0;
  for (std::size_t j = 0; j < layout.active.size(); ++j) {
    sum += layout.active[j].joint->getDistanceFactor() * peak(j);
  }
  for (const auto& m : layout.mimics) {
    sum += m.joint->getDistanceFactor() * std::abs(m.factor) * peak(m.root_index);
  }
  return sum;
}

/// Path parameters that must be sampled: breakpoints, blend midpoints (corner apexes) and input
/// waypoints. Sorted, with near-duplicates merged; always starts and ends at the path ends.
std::vector<double> validationAnchors(const vegam::PiecewisePolyPath& path) {
  const auto& breaks = path.breakpoints();
  const auto& wp_pos = path.waypointPositions();
  const double s_start = breaks.front();
  const double s_end = breaks.back();

  std::vector<double> raw;
  raw.reserve(breaks.size() * 2 + static_cast<std::size_t>(wp_pos.size()));
  for (std::size_t k = 0; k < path.numSegments(); ++k) {
    raw.push_back(breaks[k]);
    if (isBlendPiece(path, k)) raw.push_back(0.5 * (breaks[k] + breaks[k + 1]));
  }
  raw.push_back(s_end);
  for (Eigen::Index i = 0; i < wp_pos.size(); ++i) {
    raw.push_back(std::clamp(wp_pos[i], s_start, s_end));
  }
  std::sort(raw.begin(), raw.end());

  const double merge_tol = 1e-12 * (s_end - s_start);
  std::vector<double> anchors;
  anchors.reserve(raw.size() + 1);
  anchors.push_back(s_start);
  for (double s : raw) {
    if (s - anchors.back() > merge_tol && s_end - s > merge_tol) anchors.push_back(s);
  }
  anchors.push_back(s_end);
  if (anchors.size() - 1 > kMaxValidationIntervals) throwValidationBudgetExceeded("Path");
  return anchors;
}

/// [s0, s1] split into `count` equal intervals.
struct SubSegment {
  double s0;
  double s1;
  double length;  ///< Upper bound on the weighted L1 joint-space length of [s0, s1].
  std::size_t count;
};

std::size_t totalIntervals(const std::vector<SubSegment>& segments) {
  std::size_t total = 0;
  for (const auto& seg : segments) total += seg.count;
  return total;
}

/// Subdivide each anchor interval so that no step exceeds max_step. Each interval lies inside one
/// polynomial piece where every joint tangent is monotone (constant on straight pieces, monotone
/// on degree-6 blends), so the endpoint tangents bound its length.
std::vector<SubSegment> subdivideAnchors(const GroupLayout& layout,
                                         const vegam::PiecewisePolyPath& path,
                                         const std::vector<double>& anchors, double max_step) {
  const vegam::Vectors tangents = path.eval(toVector(anchors), 1);

  std::vector<SubSegment> segments;
  segments.reserve(anchors.size() - 1);
  std::size_t total_intervals = 0;
  for (std::size_t k = 0; k + 1 < anchors.size(); ++k) {
    const double s0 = anchors[k];
    const double s1 = anchors[k + 1];
    const double length = (s1 - s0) * weightedTangentNorm(layout, tangents[k], tangents[k + 1]);
    const double raw_count = length / max_step;
    if (!std::isfinite(raw_count) || raw_count > static_cast<double>(kMaxValidationIntervals))
      throwValidationBudgetExceeded("Path");
    const auto count = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(raw_count)));
    if (count > kMaxValidationIntervals - total_intervals) throwValidationBudgetExceeded("Path");
    total_intervals += count;
    segments.push_back({s0, s1, length, count});
  }
  return segments;
}

/// Add `extra` intervals: proportionally to length, then one at a time to the segment with the
/// longest step. Zero-length paths are padded evenly.
void distributeExtraIntervals(std::vector<SubSegment>& segments, std::size_t extra) {
  double total_length = 0.0;
  for (const auto& seg : segments) total_length += seg.length;

  if (!(total_length > 0.0)) {
    const std::size_t base = extra / segments.size();
    std::size_t remainder = extra % segments.size();
    for (auto& seg : segments) {
      seg.count += base + (remainder > 0 ? 1 : 0);
      if (remainder > 0) --remainder;
    }
    return;
  }

  std::size_t assigned = 0;
  for (auto& seg : segments) {
    const auto add = static_cast<std::size_t>(
        std::floor(static_cast<double>(extra) * (seg.length / total_length)));
    seg.count += add;
    assigned += add;
  }
  if (assigned == extra) return;

  auto stepOf = [&](std::size_t k) {
    return segments[k].length / static_cast<double>(segments[k].count);
  };
  using Entry = std::pair<double, std::size_t>;  // (step length, segment index)
  std::priority_queue<Entry> longest_step;
  for (std::size_t k = 0; k < segments.size(); ++k) longest_step.emplace(stepOf(k), k);
  for (std::size_t remaining = extra - assigned; remaining > 0; --remaining) {
    const std::size_t k = longest_step.top().second;
    longest_step.pop();
    ++segments[k].count;
    longest_step.emplace(stepOf(k), k);
  }
}

/// Honour MoveIt's minimum_waypoint_count by adding intervals where needed.
void ensureMinimumWaypoints(std::vector<SubSegment>& segments, const Options& options) {
  const std::size_t min_waypoints = options.minimum_waypoint_count > 1
                                        ? static_cast<std::size_t>(options.minimum_waypoint_count)
                                        : 2;
  if (min_waypoints - 1 > kMaxValidationIntervals)
    throw std::invalid_argument("minimum_waypoint_count exceeds the " +
                                std::to_string(kMaxValidationIntervals) + "-interval budget");
  const std::size_t total_intervals = totalIntervals(segments);
  if (total_intervals + 1 < min_waypoints) {
    distributeExtraIntervals(segments, min_waypoints - 1 - total_intervals);
  }
}

vegam::Vector sampleParameters(const std::vector<SubSegment>& segments) {
  vegam::Vector s(toIndex(totalIntervals(segments) + 1));
  Eigen::Index idx = 0;
  s[idx++] = segments.front().s0;
  for (const auto& seg : segments) {
    for (std::size_t j = 1; j < seg.count; ++j) {
      const double t = static_cast<double>(j) / static_cast<double>(seg.count);
      s[idx++] = seg.s0 + t * (seg.s1 - seg.s0);
    }
    s[idx++] = seg.s1;  // Exact anchor, free of rounding.
  }
  return s;
}
}  // namespace

double longestValidSegment(const GroupLayout& layout, const Options& options) {
  std::vector<const JointModel*> joints;
  joints.reserve(layout.active.size() + layout.mimics.size());
  for (const auto& a : layout.active) joints.push_back(a.joint);
  for (const auto& m : layout.mimics) joints.push_back(m.joint);

  // Validate every factor (weightedTangentNorm() relies on them too) before summing extents.
  double extent = 0.0;
  for (const auto* joint : joints) {
    const double factor = joint->getDistanceFactor();
    if (!std::isfinite(factor) || factor < 0.0)
      throw std::invalid_argument("Invalid joint distance factor: " + joint->getName());
    // A zero-weight joint adds no distance, even if unbounded (avoids inf * 0 = NaN).
    if (factor > 0.0) extent += joint->getMaximumExtent() * factor;
  }

  // An unbounded joint makes the extent infinite: fall back to max_solution_segment_length.
  double step = std::isfinite(extent) && extent > 0.0
                    ? extent * options.longest_valid_segment_fraction
                    : kInf;
  if (options.max_solution_segment_length > 0.0) {
    step = std::min(step, options.max_solution_segment_length);
  }
  if (!std::isfinite(step) || step <= 0.0) {
    throw std::invalid_argument(
        "Cannot determine collision-checking step from unbounded joint limits; set "
        "max_solution_segment_length");
  }
  return step;
}

RobotTrajectory samplePathForValidation(const RobotTrajectory& input, const GroupLayout& layout,
                                        const vegam::PiecewisePolyPath& path,
                                        const Options& options, double max_step) {
  std::vector<SubSegment> segments =
      subdivideAnchors(layout, path, validationAnchors(path), max_step);
  ensureMinimumWaypoints(segments, options);

  const auto* group = input.getGroup();
  RobotTrajectory samples(input.getRobotModel(), group);
  RobotState state = restStateFrom(input);
  for (const auto& q : path.eval(sampleParameters(segments), 0)) {
    if (!q.allFinite()) throw std::runtime_error("Non-finite blended path sample");
    layout.writeStatePositions(state, q);
    if (!state.satisfiesBounds(group, kPositionTolerance))
      throw std::runtime_error("Joint bounds violated on the blended path");
    state.update();
    samples.addSuffixWayPoint(state, 0.0);
  }
  return samples;
}
}  // namespace vegam_moveit::detail
