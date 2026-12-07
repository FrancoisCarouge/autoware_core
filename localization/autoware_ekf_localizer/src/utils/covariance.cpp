// Copyright 2022 Autoware Foundation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "covariance.hpp"

#include "state_index.hpp"

#include <autoware_utils_geometry/msg/covariance.hpp>

namespace autoware::ekf_localizer
{

using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;

std::array<double, 36> ekf_covariance_to_pose_message_covariance(const StateCovariance & P)
{
  std::array<double, 36> covariance{};
  covariance.fill(0.);

  covariance[COV_IDX::X_X] = typed::get<IDX::X, IDX::X>(P);
  covariance[COV_IDX::X_Y] = typed::get<IDX::X, IDX::Y>(P);
  covariance[COV_IDX::X_YAW] = typed::get<IDX::X, IDX::YAW>(P);
  covariance[COV_IDX::Y_X] = typed::get<IDX::Y, IDX::X>(P);
  covariance[COV_IDX::Y_Y] = typed::get<IDX::Y, IDX::Y>(P);
  covariance[COV_IDX::Y_YAW] = typed::get<IDX::Y, IDX::YAW>(P);
  covariance[COV_IDX::YAW_X] = typed::get<IDX::YAW, IDX::X>(P);
  covariance[COV_IDX::YAW_Y] = typed::get<IDX::YAW, IDX::Y>(P);
  covariance[COV_IDX::YAW_YAW] = typed::get<IDX::YAW, IDX::YAW>(P);

  return covariance;
}

std::array<double, 36> ekf_covariance_to_twist_message_covariance(const StateCovariance & P)
{
  std::array<double, 36> covariance{};
  covariance.fill(0.);

  covariance[COV_IDX::X_X] = typed::get<IDX::VX, IDX::VX>(P);
  covariance[COV_IDX::X_YAW] = typed::get<IDX::VX, IDX::WZ>(P);
  covariance[COV_IDX::YAW_X] = typed::get<IDX::WZ, IDX::VX>(P);
  covariance[COV_IDX::YAW_YAW] = typed::get<IDX::WZ, IDX::WZ>(P);

  return covariance;
}

}  // namespace autoware::ekf_localizer
