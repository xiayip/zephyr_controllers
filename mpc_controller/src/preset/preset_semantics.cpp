// SPDX-License-Identifier: Apache-2.0
#include "preset_geometry.hpp"
#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <boost/process.hpp>
#include <stdexcept>

namespace zephyr::mpc::preset {
// Keep the vehicle's single source of disabled pairs. Expand its SRDF once
// on model load, with separate executable and arguments (no shell).
std::string presetSemantics(const std::string& package) {
  namespace bp = boost::process;
  const auto exe = ament_index_cpp::get_package_prefix("xacro") + "/bin/xacro";
  const auto path = ament_index_cpp::get_package_share_directory(package) + "/config/z2.srdf.xacro";
  bp::ipstream output;
  bp::child xacro(exe, path, bp::std_out > output);
  std::string srdf(std::istreambuf_iterator<char>(output), {});
  xacro.wait();
  if (xacro.exit_code() != 0 || srdf.empty()) throw std::runtime_error("Cannot expand " + path);
  return srdf;
}
}  // namespace zephyr::mpc::preset
