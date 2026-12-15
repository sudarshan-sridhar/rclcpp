// Copyright 2026 Open Source Robotics Foundation, Inc.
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

#ifndef RCLCPP__DETAIL__WEAK_PTR_REFERS_TO_HPP_
#define RCLCPP__DETAIL__WEAK_PTR_REFERS_TO_HPP_

#include <memory>

namespace rclcpp
{
namespace detail
{

/// Check if a weak_ptr refers to the same object as a shared_ptr.
/**
 * Equivalent to `weak.lock() == shared` for a non-null shared_ptr, but only locks the
 * weak_ptr if both share ownership. This avoids the atomic writes to the control blocks of
 * all the other objects, when searching in a container. It also never destroys an object,
 * as the caller owns the only object that may be locked.
 *
 * The addresses still need to be compared, as different objects may share ownership, if
 * the aliasing constructor of shared_ptr was used.
 */
template<typename WeakT, typename SharedT>
bool
weak_ptr_refers_to(
  const std::weak_ptr<WeakT> & weak, const std::shared_ptr<SharedT> & shared) noexcept
{
  return !weak.owner_before(shared) && !shared.owner_before(weak) && weak.lock() == shared;
}

}  // namespace detail
}  // namespace rclcpp

#endif  // RCLCPP__DETAIL__WEAK_PTR_REFERS_TO_HPP_
