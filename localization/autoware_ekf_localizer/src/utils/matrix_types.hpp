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
#ifndef UTILS__MATRIX_TYPES_HPP_
#define UTILS__MATRIX_TYPES_HPP_

#include "utils/typed_linear_algebra.hpp"

namespace autoware::ekf_localizer
{
// The state: x, y [m], yaw, yaw bias [rad], vx [m/s], wz [rad/s] (IDX)
using State =
  typed::Vector<typed::Length, typed::Length, typed::Angle, typed::Angle, typed::Speed,
                typed::AngularSpeed>;
using StateCovariance = typed::Matrix<State, State>;
using StateTransition = typed::Jacobian<State, State>;

// The pose measurement: x, y [m], yaw [rad]; the twist measurement: vx [m/s], wz [rad/s]
using PoseMeasurement = typed::Vector<typed::Length, typed::Length, typed::Angle>;
using PoseMeasurementCovariance = typed::Matrix<PoseMeasurement, PoseMeasurement>;
using PoseMeasurementMatrix = typed::Jacobian<PoseMeasurement, State>;
using TwistMeasurement = typed::Vector<typed::Speed, typed::AngularSpeed>;
using TwistMeasurementCovariance = typed::Matrix<TwistMeasurement, TwistMeasurement>;
using TwistMeasurementMatrix = typed::Jacobian<TwistMeasurement, State>;
}  // namespace autoware::ekf_localizer

#endif  // UTILS__MATRIX_TYPES_HPP_
