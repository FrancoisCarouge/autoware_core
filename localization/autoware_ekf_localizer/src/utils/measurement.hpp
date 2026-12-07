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

#ifndef UTILS__MEASUREMENT_HPP_
#define UTILS__MEASUREMENT_HPP_

#include "matrix_types.hpp"

namespace autoware::ekf_localizer
{

PoseMeasurementMatrix pose_measurement_matrix();
TwistMeasurementMatrix twist_measurement_matrix();
PoseMeasurementCovariance pose_measurement_covariance(
  const std::array<double, 36ul> & covariance, const size_t smoothing_step);
TwistMeasurementCovariance twist_measurement_covariance(
  const std::array<double, 36ul> & covariance, const size_t smoothing_step);

}  // namespace autoware::ekf_localizer

#endif  // UTILS__MEASUREMENT_HPP_
