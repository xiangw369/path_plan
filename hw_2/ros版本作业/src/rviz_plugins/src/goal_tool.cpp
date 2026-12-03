/*
 * Copyright (c) 2008, Willow Garage, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include "goal_tool.h"

#include <string>

#include <tf2/convert.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include "rviz_common/display_context.hpp"
#include "rviz_common/logging.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "rviz_common/properties/string_property.hpp"

namespace rviz_plugins
{

Goal3DTool::Goal3DTool()
{
  shortcut_key_ = 'g';

  topic_property_ = new rviz_common::properties::StringProperty(
    "Topic", "goal",
    "The topic on which to publish navigation goals.",
    getPropertyContainer(), SLOT(updateTopic()), this);
}

void Goal3DTool::onInitialize()
{
  Pose3DTool::onInitialize();
  setName("3D Nav Goal");
  updateTopic();
}

void Goal3DTool::updateTopic()
{
  // ROS 1 created its own private NodeHandle here; in ROS 2 the plugin shares
  // the rviz2 node abstraction instead of spinning up a node of its own.
  auto ros_node_abs = context_->getRosNodeAbstraction().lock();
  if (!ros_node_abs) {
    RVIZ_COMMON_LOG_ERROR("Goal3DTool: no ROS node available, cannot create publisher");
    return;
  }

  node_ = ros_node_abs->get_raw_node();

  pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
    topic_property_->getStdString(), 1);

  RVIZ_COMMON_LOG_INFO_STREAM(
    "Goal3DTool: publishing goals on '" << topic_property_->getStdString() << "'");
}

void Goal3DTool::onPoseSet(double x, double y, double z, double theta)
{
  RVIZ_COMMON_LOG_WARNING("3D Goal Set");

  std::string fixed_frame = context_->getFixedFrame().toStdString();

  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = fixed_frame;
  goal.header.stamp = node_ ? node_->now() : rclcpp::Clock().now();

  goal.pose.position.x = x;
  goal.pose.position.y = y;
  goal.pose.position.z = z;

  tf2::Quaternion quat;
  quat.setRPY(0.0, 0.0, theta);
  goal.pose.orientation = tf2::toMsg(quat);

  RVIZ_COMMON_LOG_INFO_STREAM(
    "Setting goal: Frame:" << fixed_frame
                           << ", Position(" << goal.pose.position.x << ", "
                           << goal.pose.position.y << ", " << goal.pose.position.z
                           << "), Orientation(" << goal.pose.orientation.x << ", "
                           << goal.pose.orientation.y << ", " << goal.pose.orientation.z
                           << ", " << goal.pose.orientation.w << ") = Angle: " << theta);

  if (pub_) {
    pub_->publish(goal);
  }
}

}  // namespace rviz_plugins

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rviz_plugins::Goal3DTool, rviz_common::Tool)
