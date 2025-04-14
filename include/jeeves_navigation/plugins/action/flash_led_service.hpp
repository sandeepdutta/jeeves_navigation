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

#ifndef JEESVES_NAVIGATION__PLUGINS__ACTION__FLASH_LED_SERVICE_HPP_
#define JEESVES_NAVIGATION__PLUGINS__ACTION__FLASH_LED_SERVICE_HPP_

#include <string>
#include "nav2_util/node_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "behaviortree_cpp_v3/action_node.h"
#include "jeeves_msgs/srv/led_set.hpp"

namespace jeeves_navigation
{

	/**
	 * @brief A BT::ActionNodeBase 
	 */
	class FlashLedsService : public BT::ActionNodeBase
	{
	public:
	  	/**
	   	* @brief A constructor for BT::#include "behaviortree_cpp_v3/action_node.h"
	   	* @param service_node_name Service name this node creates a client for
	   	* @param conf BT node configuration
	   	*/
	  	FlashLedsService(
	    	const std::string & service_node_name,
	    	const BT::NodeConfiguration & conf);

	  	/**
	  	 * @brief The main override required by a BT service
	  	 * @return BT::NodeStatus Status of tick execution
	  	 */
	  	BT::NodeStatus tick() override;


  		/**
   		* @brief The other (optional) override required by a BT service.
        */
    	void halt() override {
    		setStatus(BT::NodeStatus::IDLE);
  		}

	  	/**
	     * @brief Creates list of BT ports
	     * @return BT::PortsList Containing basic ports along with node-specific ports
	     */
	  	static BT::PortsList providedPorts() {
	    	return BT::PortsList({
				BT::InputPort<std::string>("service_name", "jeeves_esp32/led_set", "Name of the service to call"),
	        	BT::InputPort<std::string>("led_flash", "all", "Color of the LED to flash"),
	        	BT::InputPort<int>("times", 2, "Number of times to flash the LED"),
	        	BT::InputPort<int>("duration", 1000, "Duration of the LED flash"),
	        	BT::InputPort<int>("color_red", 10, "Red value of the LED color"),
	        	BT::InputPort<int>("color_green", 10, "Green value of the LED color"),
	        	BT::InputPort<int>("color_blue", 10, "Blue value of the LED color")
	      	});
	  	}

	private:
		rclcpp::Node::SharedPtr node_;
		rclcpp::CallbackGroup::SharedPtr callback_group_;
		rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
		std::string service_name_;
		std::shared_ptr<rclcpp::Client<jeeves_msgs::srv::LedSet>> service_client_;
		std::shared_ptr<jeeves_msgs::srv::LedSet::Request> request_;
		std::chrono::milliseconds wait_for_service_timeout_;
	};
}  // namespace jeeves_navigation

#endif  // JEESVES_NAVIGATION__PLUGINS__ACTION__FLASH_LED_SERVICE_HPP_
