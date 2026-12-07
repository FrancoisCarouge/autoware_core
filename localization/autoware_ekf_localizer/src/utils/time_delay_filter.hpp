// Copyright 2026 The Autoware Contributors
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

#ifndef UTILS__TIME_DELAY_FILTER_HPP_
#define UTILS__TIME_DELAY_FILTER_HPP_

#include "utils/typed_linear_algebra.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <vector>

namespace autoware::ekf_localizer
{
/**
 * @brief An extended Kalman filter of delayed measurements, by state augmentation
 *
 * The augmented state holds the latest Steps states, newest first, and its
 * covariance the Steps x Steps blocks of their covariances, each a typed
 * matrix of the state by itself. The prediction propagates the newest state
 * and shifts the others back by one step:
 *
 *     [A 0 0]      [P00 P01 P02]                     [A P00 A' + Q  A P00  A P01]
 * F = [I 0 0], P = [P10 P11 P12], P = F P F' + Q  =  [    P00 A'    P00    P01  ]
 *     [0 I 0]      [P20 P21 P22]                     [    P10 A'    P10    P11  ]
 *
 * An update observes the state of its delay step d, y = C x_d: S = C Pdd C' + R,
 * then each block i of the gain is K_i = Pid C' S^-1, x_i += K_i (y - C x_d),
 * and P_ij -= Pid C' K_j' (the simple form). Kalman has no augmented-state
 * filter: the blocks are typed linear algebra.
 */
template <typename State, std::size_t Steps>
class TimeDelayFilter
{
public:
  using Covariance = typed::Matrix<State, State>;
  using Transition = typed::Jacobian<State, State>;
  static constexpr std::size_t steps{Steps};

  TimeDelayFilter() : x_(Steps), p_(Steps * Steps) {}

  // Every step holds the state x of covariance p, uncorrelated
  void init(const State & x, const Covariance & p)
  {
    std::ranges::fill(x_, x);
    std::ranges::fill(p_, Covariance{});
    for (std::size_t i = 0; i < Steps; ++i) {
      block(i, i) = p;
    }
  }

  // The state of a delay step, the latest by default
  [[nodiscard]] const State & x(const std::size_t step = 0) const { return x_[step]; }

  // A block of the covariance, of the latest state by default
  [[nodiscard]] const Covariance & p(const std::size_t row = 0, const std::size_t column = 0) const
  {
    return p_[row * Steps + column];
  }

  // The newest state predicted by the model, x_next, its covariance through
  // the model's Jacobian a and process noise q, and the shift of the others
  void predict(const State & x_next, const Transition & a, const Covariance & q)
  {
    const auto a_t = typed::transposed(a);
    std::shift_right(x_.begin(), x_.end(), 1);
    x_.front() = x_next;
    // in place, from the last block: a block reads its upper left neighbor
    for (std::size_t i = Steps - 1; i > 0; --i) {
      for (std::size_t j = Steps - 1; j > 0; --j) {
        block(i, j) = block(i - 1, j - 1);
      }
      block(i, 0) = block(i - 1, 0) * a_t;
    }
    for (std::size_t j = Steps - 1; j > 0; --j) {
      block(0, j) = a * block(0, j - 1);
    }
    block(0, 0) = a * block(0, 0) * a_t + q;
  }

  // The update by the measurement y of the state of a delay step, of output
  // model c and covariance r; false, and nothing changed, when the step is out
  // of range, the innovation covariance is not positive definite, or the gain
  // is not finite
  template <typename Output>
  [[nodiscard]] bool update(
    const Output & y, const typed::Jacobian<Output, State> & c,
    const typed::Matrix<Output, Output> & r, const std::size_t step)
  {
    using Gain = typed::Jacobian<State, Output>;
    using Cross = typed::Matrix<State, Output>;
    if (step >= Steps) {
      return false;
    }
    const auto c_t = typed::transposed(c);
    const typed::Matrix<Output, Output> s = c * block(step, step) * c_t + r;
    if (!typed::positive_definite(s)) {
      return false;
    }
    std::array<Cross, Steps> p_c_t;
    std::array<Gain, Steps> k;
    for (std::size_t i = 0; i < Steps; ++i) {
      p_c_t[i] = block(i, step) * c_t;
      k[i] = p_c_t[i] / s;
      if (!typed::all_finite(k[i])) {
        return false;
      }
    }
    const Output e = y - c * x_[step];
    for (std::size_t i = 0; i < Steps; ++i) {
      x_[i] = x_[i] + k[i] * e;
    }
    for (std::size_t j = 0; j < Steps; ++j) {
      const auto k_t = typed::transposed(k[j]);
      for (std::size_t i = 0; i < Steps; ++i) {
        block(i, j) = block(i, j) - p_c_t[i] * k_t;
      }
    }
    return true;
  }

private:
  [[nodiscard]] Covariance & block(const std::size_t row, const std::size_t column)
  {
    return p_[row * Steps + column];
  }

  std::vector<State> x_;
  std::vector<Covariance> p_;
};
}  // namespace autoware::ekf_localizer

#endif  // UTILS__TIME_DELAY_FILTER_HPP_
