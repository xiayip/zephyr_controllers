// SPDX-License-Identifier: Apache-2.0
#pragma once
// Keep the legacy include path; the reusable generator now lives outside MPC.
#include <cartesian_reference/ContinuousTcpPath.h>
namespace zephyr::mpc {
using reference::TcpPathLimits;
using reference::SampledTcpPath;
using reference::makeContinuousTcpPath;
}
