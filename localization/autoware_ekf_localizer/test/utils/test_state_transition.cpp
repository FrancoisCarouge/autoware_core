// Copyright 2018-2019 Autoware Foundation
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

#define _USE_MATH_DEFINES
#include "utils/state_index.hpp"
#include "utils/state_transition.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>

namespace autoware::ekf_localizer
{

namespace
{
using mp_units::si::second;

// The Euclidean norm of the numerical values of a typed matrix, each in its own unit
template <typename Typed>
double norm(const Typed & m)
{
  double sum = 0.;
  for (std::size_t i = 0; i < Typed::rows; ++i) {
    for (std::size_t j = 0; j < Typed::columns; ++j) {
      sum += typed::value_at(m, i, j) * typed::value_at(m, i, j);
    }
  }
  return std::sqrt(sum);
}
}  // namespace

TEST(StateTransition, normalize_yaw)
{
  const double tolerance = 1e-6;
  EXPECT_NEAR(normalize_yaw(M_PI * 4 / 3), -M_PI * 2 / 3, tolerance);
  EXPECT_NEAR(normalize_yaw(-M_PI * 4 / 3), M_PI * 2 / 3, tolerance);
  EXPECT_NEAR(normalize_yaw(M_PI * 9 / 2), M_PI * 1 / 2, tolerance);
  EXPECT_NEAR(normalize_yaw(M_PI * 4), M_PI * 0, tolerance);
}

TEST(predict_next_state, predict_next_state)
{
  // This function is the definition of state transition so we just check
  // if the calculation is done according to the formula
  const State x_curr =
    typed::from_values<State>(2., 3., M_PI / 2., M_PI / 4., 10., 2. * M_PI / 3.);

  const auto dt = 0.5 * second;

  const State x_next = predict_next_state(x_curr, dt);

  const double tolerance = 1e-10;
  EXPECT_NEAR(typed::get<0>(x_next), 2. + 10. * std::cos(M_PI / 2. + M_PI / 4.) * 0.5, tolerance);
  EXPECT_NEAR(typed::get<1>(x_next), 3. + 10. * std::sin(M_PI / 2. + M_PI / 4.) * 0.5, tolerance);
  EXPECT_NEAR(typed::get<2>(x_next), normalize_yaw(M_PI / 2. + M_PI / 3.), tolerance);
  EXPECT_NEAR(typed::get<3>(x_next), typed::get<3>(x_curr), tolerance);
  EXPECT_NEAR(typed::get<4>(x_next), typed::get<4>(x_curr), tolerance);
  EXPECT_NEAR(typed::get<5>(x_next), typed::get<5>(x_curr), tolerance);
}

TEST(create_state_transition_matrix, NumericalApproximation)
{
  // The transition matrix A = df / dx
  // We check if df = A * dx approximates f(x + dx) - f(x)

  {
    // check around x = 0
    const auto dt = 0.1 * second;
    const State dx = typed::from_values<State>(0.1, 0.1, 0.1, 0.1, 0.1, 0.1);
    const State x{};

    const StateTransition a = create_state_transition_matrix(x, dt);
    const State df = State{predict_next_state(State{x + dx}, dt) - predict_next_state(x, dt)};

    EXPECT_LT(norm(State{df - State{a * dx}}), 2e-3);
  }

  {
    // check around random x
    const auto dt = 0.1 * second;
    const State dx = typed::from_values<State>(0.1, 0.1, 0.1, 0.1, 0.1, 0.1);
    const State x = typed::from_values<State>(0.1, 0.2, 0.1, 0.4, 0.1, 0.3);

    const StateTransition a = create_state_transition_matrix(x, dt);
    const State df = State{predict_next_state(State{x + dx}, dt) - predict_next_state(x, dt)};

    EXPECT_LT(norm(State{df - State{a * dx}}), 5e-3);
  }
}

TEST(process_noise_covariance, process_noise_covariance)
{
  using Yaw = typed::Element<StateCovariance, IDX::YAW, IDX::YAW>;
  using Vx = typed::Element<StateCovariance, IDX::VX, IDX::VX>;
  using Wz = typed::Element<StateCovariance, IDX::WZ, IDX::WZ>;
  const StateCovariance q =
    process_noise_covariance(1. * Yaw::reference, 2. * Vx::reference, 3. * Wz::reference);
  EXPECT_EQ((typed::get<2, 2>(q)), 1.);  // for yaw
  EXPECT_EQ((typed::get<4, 4>(q)), 2.);  // for vx
  EXPECT_EQ((typed::get<5, 5>(q)), 3.);  // for wz

  // Make sure other elements are zero
  EXPECT_EQ(
    norm(process_noise_covariance(0. * Yaw::reference, 0. * Vx::reference, 0. * Wz::reference)),
    0.);
}

}  // namespace autoware::ekf_localizer
