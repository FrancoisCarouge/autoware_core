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

#ifndef UTILS__STATE_TRANSITION_HPP_
#define UTILS__STATE_TRANSITION_HPP_

#include "matrix_types.hpp"
#include "state_index.hpp"

namespace autoware::ekf_localizer
{

double normalize_yaw(const double & yaw);
State predict_next_state(const State & X_curr, const typed::Duration dt);
StateTransition create_state_transition_matrix(const State & X_curr, const typed::Duration dt);
StateCovariance process_noise_covariance(
  const typed::Element<StateCovariance, IDX::YAW, IDX::YAW> proc_cov_yaw_d,
  const typed::Element<StateCovariance, IDX::VX, IDX::VX> proc_cov_vx_d,
  const typed::Element<StateCovariance, IDX::WZ, IDX::WZ> proc_cov_wz_d);

}  // namespace autoware::ekf_localizer

#endif  // UTILS__STATE_TRANSITION_HPP_
