// Copyright (c) 2021 Samsung Research America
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

#include <chrono>
#include <string>

#include "jeeves_navigation/plugins/decorator/tick_while_running.hpp"

namespace jeeves_navigation
{

TickWhileRunning::TickWhileRunning(
  	const std::string & name,
  	const BT::NodeConfiguration & conf)
: BT::DecoratorNode(name, conf),
  	first_time_(true)
{
	node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
	RCLCPP_INFO(node_->get_logger(), "TickWhileRunning constructor");
}

BT::NodeStatus TickWhileRunning::tick()
{
  	setStatus(BT::NodeStatus::RUNNING);

    BT::NodeStatus child_state;
	RCLCPP_INFO(node_->get_logger(), "TickWhileRunning tick");
	do {
		child_state = child_node_->executeTick();
	} while (child_state == BT::NodeStatus::RUNNING);
	RCLCPP_INFO(node_->get_logger(), "TickWhileRunning tick done");
    switch (child_state) {
      	case BT::NodeStatus::SUCCESS:
        	return BT::NodeStatus::SUCCESS;

      	case BT::NodeStatus::FAILURE:
        return BT::NodeStatus::FAILURE;

      	default:
        	return BT::NodeStatus::FAILURE;
    }
}

}  // namespace jeeves_navigation

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  	factory.registerNodeType<jeeves_navigation::TickWhileRunning>("TickWhileRunning");
}
