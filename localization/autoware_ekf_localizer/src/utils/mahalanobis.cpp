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

#include "mahalanobis.hpp"

#include <cmath>

namespace autoware::ekf_localizer
{

template <typename Measurement>
double squared_mahalanobis(
  const Measurement & x, const Measurement & y, const typed::Matrix<Measurement, Measurement> & C)
{
  const Measurement d = x - y;
  // d^T C^-1 d, of the units of d over themselves
  return (typed::transposed(d) / C * d).template at<>().numerical_value_in(mp_units::one);
}

template <typename Measurement>
double mahalanobis(
  const Measurement & x, const Measurement & y, const typed::Matrix<Measurement, Measurement> & C)
{
  return std::sqrt(squared_mahalanobis(x, y, C));
}

template double squared_mahalanobis(
  const PoseMeasurement &, const PoseMeasurement &, const PoseMeasurementCovariance &);
template double squared_mahalanobis(
  const TwistMeasurement &, const TwistMeasurement &, const TwistMeasurementCovariance &);
template double mahalanobis(
  const PoseMeasurement &, const PoseMeasurement &, const PoseMeasurementCovariance &);
template double mahalanobis(
  const TwistMeasurement &, const TwistMeasurement &, const TwistMeasurementCovariance &);

}  // namespace autoware::ekf_localizer
