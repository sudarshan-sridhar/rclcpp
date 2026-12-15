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

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <exception>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/allocator.h"
#include "rosidl_runtime_c/type_hash.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "test_msgs/msg/arrays.hpp"
#include "test_msgs/msg/basic_types.hpp"
#include "test_msgs/msg/bounded_sequences.hpp"
#include "test_msgs/msg/strings.hpp"
#include "test_msgs/srv/arrays.hpp"
#include "test_msgs/srv/basic_types.hpp"
#include "test_msgs/srv/empty.hpp"
#include "type_description_interfaces/srv/get_type_description.hpp"

class TestNodeTypeCacheConcurrency : public ::testing::Test
{
public:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
  }

  void TearDown() override
  {
    rclcpp::shutdown();
  }
};

template<typename MessageT>
std::string type_hash_string()
{
  const rosidl_message_type_support_t * ts =
    rosidl_typesupport_cpp::get_message_type_support_handle<MessageT>();
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  char * hash_str = nullptr;
  if (RCUTILS_RET_OK != rosidl_stringify_type_hash(
      ts->get_type_hash_func(ts), allocator, &hash_str))
  {
    return "";
  }
  std::string ret(hash_str);
  allocator.deallocate(hash_str, allocator.state);
  return ret;
}

TEST_F(TestNodeTypeCacheConcurrency, concurrent_entity_create_destroy)
{
  // Entities of one node can be created on one thread while an executor thread
  // finalizes others, and all of them register their types in the node's type
  // cache in rcl. Turning service introspection on and off creates and destroys
  // the service event publisher, which does the same. ~/get_type_description
  // reads that cache at the same time.
  using GetTypeDescription = type_description_interfaces::srv::GetTypeDescription;
  // Ask for a type that stays registered and for ones that come and go.
  const std::string kept_hash = type_hash_string<test_msgs::msg::BasicTypes>();
  const std::string changing_hash = type_hash_string<test_msgs::msg::Arrays>();
  const std::string event_hash = type_hash_string<test_msgs::srv::Empty::Event>();
  ASSERT_FALSE(kept_hash.empty());
  ASSERT_FALSE(changing_hash.empty());
  ASSERT_FALSE(event_hash.empty());

  rclcpp::NodeOptions node_options;
  node_options.append_parameter_override("start_type_description_service", true);
  auto node = std::make_shared<rclcpp::Node>("node", "ns", node_options);
  auto client_node = std::make_shared<rclcpp::Node>("client_node", "ns");

  // Keeps test_msgs/msg/BasicTypes registered for the whole test.
  auto keep_pub = node->create_publisher<test_msgs::msg::BasicTypes>("keep", 10);
  auto type_client = client_node->create_client<GetTypeDescription>(
    "/ns/node/get_type_description");
  ASSERT_TRUE(type_client->wait_for_service(std::chrono::seconds(10)));

  // Their introspection is turned on and off while the other threads run.
  auto introspected_service = node->create_service<test_msgs::srv::Empty>(
    "introspected",
    [](test_msgs::srv::Empty::Request::SharedPtr, test_msgs::srv::Empty::Response::SharedPtr) {
    });
  auto introspected_client = node->create_client<test_msgs::srv::Empty>("introspected");

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.add_node(client_node);
  std::thread spin_thread([&executor]() {executor.spin();});

  constexpr size_t kThreadsPerFunction = 4;
  constexpr size_t kIterations = 200;
  std::atomic<bool> done{false};
  std::atomic<size_t> failures{0};
  const std::vector<std::function<void()>> create_and_destroy = {
    [&node]() {
      auto pub = node->create_publisher<test_msgs::msg::Arrays>("arrays", 10);
      auto pub_shared = node->create_publisher<test_msgs::msg::BasicTypes>("basic", 10);
      auto client = node->create_client<test_msgs::srv::Arrays>("srv_arrays");
    },
    [&node]() {
      auto sub = node->create_subscription<test_msgs::msg::Strings>(
        "strings", 10, [](test_msgs::msg::Strings::ConstSharedPtr) {});
      auto client = node->create_client<test_msgs::srv::BasicTypes>("srv_basic");
      auto pub_shared = node->create_publisher<test_msgs::msg::BasicTypes>("basic", 10);
    },
    [&node]() {
      auto service = node->create_service<test_msgs::srv::Empty>(
        "srv_empty",
        [](test_msgs::srv::Empty::Request::SharedPtr, test_msgs::srv::Empty::Response::SharedPtr) {
        });
      auto pub = node->create_publisher<test_msgs::msg::BoundedSequences>("bounded", 10);
    },
  };

  std::vector<std::thread> threads;
  for (size_t t = 0; t < kThreadsPerFunction; ++t) {
    for (const auto & create_and_destroy_once : create_and_destroy) {
      threads.emplace_back(
        [&failures, create_and_destroy_once]() {
          try {
            for (size_t i = 0; i < kIterations; ++i) {
              create_and_destroy_once();
            }
          } catch (const std::exception & e) {
            std::cerr << "entity thread failed: " << e.what() << std::endl;
            ++failures;
          }
        });
    }
  }
  const size_t num_creator_threads = threads.size();

  threads.emplace_back(
    [&]() {
      const auto clock = node->get_clock();
      const auto qos = rclcpp::SystemDefaultsQoS();
      try {
        for (size_t i = 0; !done; ++i) {
          const rcl_service_introspection_state_t state = (0 == i % 2) ?
          RCL_SERVICE_INTROSPECTION_CONTENTS : RCL_SERVICE_INTROSPECTION_OFF;
          introspected_service->configure_introspection(clock, qos, state);
          introspected_client->configure_introspection(clock, qos, state);
        }
      } catch (const std::exception & e) {
        std::cerr << "introspection thread failed: " << e.what() << std::endl;
        ++failures;
      }
    });

  threads.emplace_back(
    [&]() {
      const std::vector<std::string> hashes = {kept_hash, changing_hash, event_hash};
      const std::vector<std::string> names = {
        "test_msgs/msg/BasicTypes", "test_msgs/msg/Arrays", "test_msgs/srv/Empty_Event"};
      try {
        for (size_t i = 0; !done; ++i) {
          const size_t which = i % hashes.size();
          auto request = std::make_shared<GetTypeDescription::Request>();
          request->type_hash = hashes[which];
          request->include_type_sources = true;
          auto future = type_client->async_send_request(request);
          if (std::future_status::ready != future.wait_for(std::chrono::seconds(10))) {
            std::cerr << "~/get_type_description did not answer in time" << std::endl;
            ++failures;
            return;
          }
          auto response = future.get();
          if (0 == which && !response->successful) {
            std::cerr << "kept type not found: " << response->failure_reason << std::endl;
            ++failures;
          }
          if (response->successful &&
          names[which] != response->type_description.type_description.type_name)
          {
            std::cerr << "unexpected type: " <<
              response->type_description.type_description.type_name << std::endl;
            ++failures;
          }
        }
      } catch (const std::exception & e) {
        std::cerr << "type description thread failed: " << e.what() << std::endl;
        ++failures;
      }
    });

  for (size_t i = 0; i < num_creator_threads; ++i) {
    threads[i].join();
  }
  done = true;
  for (size_t i = num_creator_threads; i < threads.size(); ++i) {
    threads[i].join();
  }
  executor.cancel();
  spin_thread.join();

  EXPECT_EQ(0u, failures.load());
}
