// Copyright 2026 Sudarshan Sridhar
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

#ifndef RCLCPP__DETAIL__RCL_NODE_MUTEX_HPP_
#define RCLCPP__DETAIL__RCL_NODE_MUTEX_HPP_

#include <memory>
#include <mutex>

#include "rcl/node.h"

#include "rclcpp/macros.hpp"
#include "rclcpp/visibility_control.hpp"

namespace rclcpp
{
namespace detail
{

/// Return the mutex that serializes changes to the given rcl node's type cache.
/**
 * rcl_publisher_init(), rcl_subscription_init(), rcl_client_init(),
 * rcl_service_init() and the matching fini functions (also the rcl_action and
 * rcl_lifecycle ones built on them) update the node's type cache, which rcl
 * does not synchronize.
 * So do rcl_client_configure_service_introspection(),
 * rcl_service_configure_service_introspection() and the rcl_action versions,
 * because they create or destroy the service event publisher.
 * An executor thread may finalize an entity while another thread creates one
 * on the same node, so rclcpp makes those calls while holding this mutex,
 * usually through RclNodeLock.
 *
 * For node handles created by rclcpp::node_interfaces::NodeBase the mutex is
 * per node: it is owned by the deleter of the node handle and found with
 * std::get_deleter(), so it lives exactly as long as the node handle.
 * Any other node handle (for example one made by hand around an rcl_node_t)
 * has no such deleter, and for those a single process wide mutex is returned.
 * That fallback is still correct, it only serializes these calls across all
 * such nodes instead of per node.
 *
 * \param[in] node_handle the shared rcl node handle
 * \return the mutex, never nullptr
 */
RCLCPP_PUBLIC
std::shared_ptr<std::mutex>
get_rcl_node_mutex(const std::shared_ptr<const rcl_node_t> & node_handle);

/// Hold the mutex from get_rcl_node_mutex() for the lifetime of this object.
/**
 * Wrap each rcl call that touches the node's type cache in a scope:
 *
 * ```cpp
 * rcl_ret_t ret;
 * {
 *   rclcpp::detail::RclNodeLock lock(node_handle);
 *   ret = rcl_publisher_fini(publisher, node_handle.get());
 * }
 * ```
 *
 * Do not call back into rclcpp or user code while holding it.
 */
class RclNodeLock
{
public:
  explicit RclNodeLock(const std::shared_ptr<const rcl_node_t> & node_handle)
  : mutex_(get_rcl_node_mutex(node_handle)), lock_(*mutex_)
  {}

private:
  RCLCPP_DISABLE_COPY(RclNodeLock)

  std::shared_ptr<std::mutex> mutex_;
  std::lock_guard<std::mutex> lock_;
};

}  // namespace detail
}  // namespace rclcpp

#endif  // RCLCPP__DETAIL__RCL_NODE_MUTEX_HPP_
