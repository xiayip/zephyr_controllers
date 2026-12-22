// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <pinocchio/multibody/geometry.hpp>

namespace zephyr::mpc {
// Convert only closed, consistently wound convex meshes to equivalent Coal
// convex shapes at configuration time; concave/open meshes remain unchanged.
size_t accelerateConvexCollisionMeshes(pinocchio::GeometryModel& geometry);
}  // namespace zephyr::mpc
