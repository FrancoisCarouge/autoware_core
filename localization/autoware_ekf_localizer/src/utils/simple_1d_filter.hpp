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

#ifndef UTILS__SIMPLE_1D_FILTER_HPP_
#define UTILS__SIMPLE_1D_FILTER_HPP_

#include "utils/typed_linear_algebra.hpp"

#include <fcarouge/kalman.hpp>

#include <mp-units/systems/si.h>

namespace autoware::ekf_localizer
{
/**
 * @brief A scalar random walk filtered from direct observations, in a unit
 *
 * The prediction adds the process variance rate times dt squared, the update
 * blends the observation with the gain var / (var + obs_var), in the simple
 * form (1 - K) var. Until initialized, the first update initializes.
 */
template <auto Unit>
class Simple1DFilter
{
public:
  using Value = mp_units::quantity<Unit, double>;
  using Variance = mp_units::quantity<Unit * Unit, double>;
  using VarianceRate =
    mp_units::quantity<Unit * Unit / (mp_units::si::second * mp_units::si::second), double>;
  using Duration = mp_units::quantity<mp_units::si::second, double>;

  void init(const Value obs, const Variance obs_var)
  {
    filter_.x(obs);
    filter_.p(obs_var);
    initialized_ = true;
  }

  void update(const Value obs, const Variance obs_var, const Duration dt)
  {
    if (!initialized_) {
      init(obs, obs_var);
      return;
    }

    filter_.q(Variance{proc_var_x_c_ * dt * dt});
    filter_.predict();
    filter_.r(obs_var);
    filter_.update(obs);
  }

  void set_proc_var(const VarianceRate proc_var) { proc_var_x_c_ = proc_var; }
  [[nodiscard]] Value get_x() const { return filter_.x(); }
  [[nodiscard]] Variance get_var() const { return filter_.p(); }

private:
  [[nodiscard]] static auto make_filter()
  {
    return fcarouge::kalman{
      fcarouge::state{Value{}},
      fcarouge::output<Value>,
      fcarouge::estimate_uncertainty{Variance{1e9 * Variance::reference}},
      fcarouge::process_uncertainty{Variance{}},
      fcarouge::output_uncertainty{Variance{}},
      fcarouge::simple_form};
  }

  bool initialized_{false};
  decltype(make_filter()) filter_{make_filter()};
  VarianceRate proc_var_x_c_{};
};
}  // namespace autoware::ekf_localizer

#endif  // UTILS__SIMPLE_1D_FILTER_HPP_
