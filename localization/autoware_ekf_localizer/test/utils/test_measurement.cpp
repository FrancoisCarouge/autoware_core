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

#include "utils/measurement.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <vector>

namespace autoware::ekf_localizer
{

namespace
{
// The numerical values of a typed matrix, row by row, each in its own unit
template <typename Typed>
std::vector<double> values(const Typed & m)
{
  std::vector<double> result;
  for (std::size_t i = 0; i < Typed::rows; ++i) {
    for (std::size_t j = 0; j < Typed::columns; ++j) {
      result.push_back(typed::value_at(m, i, j));
    }
  }
  return result;
}
}  // namespace

TEST(Measurement, pose_measurement_matrix)
{
  const PoseMeasurementMatrix m = pose_measurement_matrix();
  const std::vector<double> expected{1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0};
  EXPECT_EQ(values(m), expected);
}

TEST(Measurement, twist_measurement_matrix)
{
  const TwistMeasurementMatrix m = twist_measurement_matrix();
  const std::vector<double> expected{0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1};
  EXPECT_EQ(values(m), expected);
}

TEST(Measurement, pose_measurement_covariance)
{
  {
    const std::array<double, 36> covariance = {1, 2, 0, 0, 0, 3, 4, 5, 0, 0, 0, 6,
                                               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                               0, 0, 0, 0, 0, 0, 7, 8, 0, 0, 0, 9};

    const PoseMeasurementCovariance m = pose_measurement_covariance(covariance, 2);

    const std::vector<double> expected{2, 4, 6, 8, 10, 12, 14, 16, 18};

    EXPECT_EQ(values(m), expected);
  }

  {
    // Make sure that other elements are not changed
    std::array<double, 36> covariance{};
    covariance.fill(0);
    const PoseMeasurementCovariance m = pose_measurement_covariance(covariance, 2.);
    EXPECT_EQ(values(m), std::vector<double>(9, 0.));
  }
}

TEST(Measurement, twist_measurement_covariance)
{
  {
    const std::array<double, 36> covariance = {1, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 6,
                                               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                               0, 0, 0, 0, 0, 0, 3, 0, 0, 0, 0, 4};

    const TwistMeasurementCovariance m = twist_measurement_covariance(covariance, 2);

    const std::vector<double> expected{2, 4, 6, 8};

    EXPECT_EQ(values(m), expected);
  }

  {
    // Make sure that other elements are not changed
    std::array<double, 36> covariance{};
    covariance.fill(0);
    const TwistMeasurementCovariance m = twist_measurement_covariance(covariance, 2.);
    EXPECT_EQ(values(m), std::vector<double>(4, 0.));
  }
}

}  // namespace autoware::ekf_localizer
