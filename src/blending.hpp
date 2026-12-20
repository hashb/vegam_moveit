// SPDX-License-Identifier: MIT
// Corner blending of the planner's waypoints into a C2 geometric path.
#pragma once

#include "joint_limits.hpp"

#include <cstddef>
#include <cstdint>

namespace vegam_moveit::detail {
/// Blend, collinear and smoothing tolerances; all are halved on each collision retry.
struct BlendTolerances {
  double blend;
  double collinear;
  double smooth;

  void halve() {
    blend *= 0.5;
    collinear *= 0.5;
    smooth *= 0.5;
  }
};

struct CandidatePath {
  vegam::PiecewisePolyPathPtr path;
  /// The path is not exactly the input polyline, i.e. blending or collinear simplification may
  /// have moved it into collision. Only such paths can be fixed by retrying with less blending.
  bool deviates_from_input = false;
};

/// Build a C2 path through `points` (always the planner's waypoints, never a previous attempt's
/// blend), optionally smoothed. On retries, blending failures are reported as runtime errors.
CandidatePath buildCandidatePath(const vegam::Vectors& points, const EffectiveLimits& lim,
                                 const BlendTolerances& tol, std::int64_t retries);

/// True if polynomial piece `piece` of `path` is a corner blend rather than a straight segment.
bool isBlendPiece(const vegam::PiecewisePolyPath& path, std::size_t piece);
}  // namespace vegam_moveit::detail
