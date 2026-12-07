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

#ifndef UTILS__NUMERIC_HPP_
#define UTILS__NUMERIC_HPP_

#include <cmath>

namespace autoware::ekf_localizer
{

// Whether a typed vector or matrix holds an infinite, or a NaN, element
template <typename Typed>
bool has_inf(const Typed & v)
{
  for (const double value : v.data().data()) {
    if (std::isinf(value)) {
      return true;
    }
  }
  return false;
}

template <typename Typed>
bool has_nan(const Typed & v)
{
  for (const double value : v.data().data()) {
    if (std::isnan(value)) {
      return true;
    }
  }
  return false;
}

}  // namespace autoware::ekf_localizer

#endif  // UTILS__NUMERIC_HPP_
