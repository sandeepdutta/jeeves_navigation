// Copyright (c) 2019 Samsung Research America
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

#include <string>
#include <memory>

#include "jeeves_navigation/plugins/action/flash_led_service.hpp"

namespace jeeves_navigation
{

	FlashLedsService::FlashLedsService(
    	const std::string & service_node_name,
    	const BT::NodeConfiguration & conf)
  	: BT::ActionNodeBase(service_node_name, conf)
  	{
    	RCLCPP_INFO(rclcpp::get_logger("FlashLedsService"), "FlashLedsService constructor");
		node_ = config().blackboard->template get<rclcpp::Node::SharedPtr>("node");
    	callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    	callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
		getInput("service_name", service_name_);
		service_client_ = node_->create_client<jeeves_msgs::srv::LedSet>(service_name_, rclcpp::ServicesQoS().get_rmw_qos_profile(), callback_group_);
		wait_for_service_timeout_ = config().blackboard->template get<std::chrono::milliseconds>("wait_for_service_timeout");
		if (!service_client_->wait_for_service(wait_for_service_timeout_)) {
			RCLCPP_ERROR(node_->get_logger(), "Service %s not available after waiting for %.2fs", service_name_.c_str(), wait_for_service_timeout_.count() / 1000.0);
			throw std::runtime_error("Service not available");
		}
		request_ = std::make_shared<jeeves_msgs::srv::LedSet::Request>();
  	}

	BT::NodeStatus FlashLedsService::tick() {
  		std::string led_flash;
  		getInput("led_flash", led_flash);
  		getInput("duration", request_->flash_speed);
  		getInput("color_red", request_->red);
  		getInput("color_green", request_->green);
  		getInput("color_blue", request_->blue);
  		getInput("times", request_->flash_times);
  		request_->led_cmd = jeeves_msgs::srv::LedSet::Request::LED_FLASH;
		auto future_result = service_client_->async_send_request(request_);
		// wait for the service to complete
		callback_group_executor_.spin_until_future_complete(future_result);
		RCLCPP_INFO(node_->get_logger(), "FlashLedsService completed");
		return BT::NodeStatus::SUCCESS;
	}
}  // namespace jeeves_navigation

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  	factory.registerNodeType<jeeves_navigation::FlashLedsService>("FlashLeds");
}
