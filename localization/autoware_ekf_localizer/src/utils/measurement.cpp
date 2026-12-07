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

#include "measurement.hpp"

#include "state_index.hpp"

#include <autoware_utils_geometry/msg/covariance.hpp>

namespace autoware::ekf_localizer
{

PoseMeasurementMatrix pose_measurement_matrix()
{
  PoseMeasurementMatrix c{};
  typed::set<0, IDX::X>(c, 1.0);    // for pos x
  typed::set<1, IDX::Y>(c, 1.0);    // for pos y
  typed::set<2, IDX::YAW>(c, 1.0);  // for yaw
  return c;
}

TwistMeasurementMatrix twist_measurement_matrix()
{
  TwistMeasurementMatrix c{};
  typed::set<0, IDX::VX>(c, 1.0);  // for vx
  typed::set<1, IDX::WZ>(c, 1.0);  // for wz
  return c;
}

PoseMeasurementCovariance pose_measurement_covariance(
  const std::array<double, 36ul> & covariance, const size_t smoothing_step)
{
  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  const double scale = static_cast<double>(smoothing_step);
  PoseMeasurementCovariance r;
  typed::set<0, 0>(r, covariance.at(COV_IDX::X_X) * scale);
  typed::set<0, 1>(r, covariance.at(COV_IDX::X_Y) * scale);
  typed::set<0, 2>(r, covariance.at(COV_IDX::X_YAW) * scale);
  typed::set<1, 0>(r, covariance.at(COV_IDX::Y_X) * scale);
  typed::set<1, 1>(r, covariance.at(COV_IDX::Y_Y) * scale);
  typed::set<1, 2>(r, covariance.at(COV_IDX::Y_YAW) * scale);
  typed::set<2, 0>(r, covariance.at(COV_IDX::YAW_X) * scale);
  typed::set<2, 1>(r, covariance.at(COV_IDX::YAW_Y) * scale);
  typed::set<2, 2>(r, covariance.at(COV_IDX::YAW_YAW) * scale);
  return r;
}

TwistMeasurementCovariance twist_measurement_covariance(
  const std::array<double, 36ul> & covariance, const size_t smoothing_step)
{
  using COV_IDX = autoware_utils_geometry::xyzrpy_covariance_index::XYZRPY_COV_IDX;
  const double scale = static_cast<double>(smoothing_step);
  TwistMeasurementCovariance r;
  typed::set<0, 0>(r, covariance.at(COV_IDX::X_X) * scale);
  typed::set<0, 1>(r, covariance.at(COV_IDX::X_YAW) * scale);
  typed::set<1, 0>(r, covariance.at(COV_IDX::YAW_X) * scale);
  typed::set<1, 1>(r, covariance.at(COV_IDX::YAW_YAW) * scale);
  return r;
}

}  // namespace autoware::ekf_localizer
