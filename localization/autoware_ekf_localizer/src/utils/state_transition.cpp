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

#include "state_transition.hpp"

#include "matrix_types.hpp"
#include "state_index.hpp"

#include <cmath>

namespace autoware::ekf_localizer
{

double normalize_yaw(const double & yaw)
{
  // FIXME(IshitaTakeshi) I think the computation here can be simplified
  // FIXME(IshitaTakeshi) Rename the function. This is not normalization
  return std::atan2(std::sin(yaw), std::cos(yaw));
}

/*  == Nonlinear model ==
 *
 * x_{k+1}   = x_k + vx_k * cos(yaw_k + b_k) * dt
 * y_{k+1}   = y_k + vx_k * sin(yaw_k + b_k) * dt
 * yaw_{k+1} = yaw_k + (wz_k) * dt
 * b_{k+1}   = b_k
 * vx_{k+1}  = vx_k
 * wz_{k+1}  = wz_k
 *
 * (b_k : yaw_bias_k)
 */

State predict_next_state(const State & X_curr, const typed::Duration dt_quantity)
{
  const double dt = dt_quantity.numerical_value_in(mp_units::si::second);
  const double x = typed::get<IDX::X>(X_curr);
  const double y = typed::get<IDX::Y>(X_curr);
  const double yaw = typed::get<IDX::YAW>(X_curr);
  const double yaw_bias = typed::get<IDX::YAWB>(X_curr);
  const double vx = typed::get<IDX::VX>(X_curr);
  const double wz = typed::get<IDX::WZ>(X_curr);

  State x_next;
  typed::set<IDX::X>(x_next, x + vx * std::cos(yaw + yaw_bias) * dt);  // dx = v * cos(yaw)
  typed::set<IDX::Y>(x_next, y + vx * std::sin(yaw + yaw_bias) * dt);  // dy = v * sin(yaw)
  typed::set<IDX::YAW>(x_next, normalize_yaw(yaw + wz * dt));          // dyaw = omega + omega_bias
  typed::set<IDX::YAWB>(x_next, yaw_bias);
  typed::set<IDX::VX>(x_next, vx);
  typed::set<IDX::WZ>(x_next, wz);
  return x_next;
}

/*  == Linearized model ==
 *
 * A = [ 1, 0, -vx*sin(yaw+b)*dt, -vx*sin(yaw+b)*dt, cos(yaw+b)*dt,  0]
 *     [ 0, 1,  vx*cos(yaw+b)*dt,  vx*cos(yaw+b)*dt, sin(yaw+b)*dt,  0]
 *     [ 0, 0,                 1,                 0,             0, dt]
 *     [ 0, 0,                 0,                 1,             0,  0]
 *     [ 0, 0,                 0,                 0,             1,  0]
 *     [ 0, 0,                 0,                 0,             0,  1]
 *
 * Its elements are in the quotients of the state units: m/rad, s, ...
 */
StateTransition create_state_transition_matrix(
  const State & X_curr, const typed::Duration dt_quantity)
{
  const double dt = dt_quantity.numerical_value_in(mp_units::si::second);
  const double yaw = typed::get<IDX::YAW>(X_curr);
  const double yaw_bias = typed::get<IDX::YAWB>(X_curr);
  const double vx = typed::get<IDX::VX>(X_curr);

  StateTransition a = typed::identity<StateTransition>;
  typed::set<IDX::X, IDX::YAW>(a, -vx * sin(yaw + yaw_bias) * dt);
  typed::set<IDX::X, IDX::YAWB>(a, -vx * sin(yaw + yaw_bias) * dt);
  typed::set<IDX::X, IDX::VX>(a, cos(yaw + yaw_bias) * dt);
  typed::set<IDX::Y, IDX::YAW>(a, vx * cos(yaw + yaw_bias) * dt);
  typed::set<IDX::Y, IDX::YAWB>(a, vx * cos(yaw + yaw_bias) * dt);
  typed::set<IDX::Y, IDX::VX>(a, sin(yaw + yaw_bias) * dt);
  typed::set<IDX::YAW, IDX::WZ>(a, dt);
  return a;
}

StateCovariance process_noise_covariance(
  const typed::Element<StateCovariance, IDX::YAW, IDX::YAW> proc_cov_yaw_d,
  const typed::Element<StateCovariance, IDX::VX, IDX::VX> proc_cov_vx_d,
  const typed::Element<StateCovariance, IDX::WZ, IDX::WZ> proc_cov_wz_d)
{
  StateCovariance q{};
  q.at<IDX::YAW, IDX::YAW>(proc_cov_yaw_d);  // for yaw
  q.at<IDX::VX, IDX::VX>(proc_cov_vx_d);     // for vx
  q.at<IDX::WZ, IDX::WZ>(proc_cov_wz_d);     // for wz
  return q;
}

}  // namespace autoware::ekf_localizer
