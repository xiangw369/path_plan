/*
 * Copyright (c) 2012, Willow Garage, Inc.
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

// NOTE: this display depends on the `multi_map_server` package, which is not
// part of this workspace (the ROS 1 build did not compile this file either -
// it is commented out in CMakeLists.txt). The source is converted to the ROS 2
// API for completeness; enable it once multi_map_server has a ROS 2 port.

#ifndef MULTI_PROB_MAP_DISPLAY_H
#define MULTI_PROB_MAP_DISPLAY_H

#ifndef Q_MOC_RUN
# include <mutex>
# include <string>
# include <vector>

# include <OgreTexture.h>
# include <OgreMaterial.h>
# include <OgreVector3.h>

# include <nav_msgs/msg/map_meta_data.hpp>
# include <nav_msgs/msg/occupancy_grid.hpp>
# include <rclcpp/time.hpp>

# include <multi_map_server/msg/multi_occupancy_grid.hpp>

# include "rviz_common/ros_topic_display.hpp"
# include "rviz_common/properties/property.hpp"
#endif

namespace Ogre
{
class ManualObject;
}

namespace rviz_common
{
namespace properties
{
class RosTopicProperty;
}
}

namespace rviz_plugins
{

/**
 * \class MultiProbMapDisplay
 * \brief Displays a set of maps along the XY plane.
 */
class MultiProbMapDisplay
  : public rviz_common::RosTopicDisplay<multi_map_server::msg::MultiOccupancyGrid>
{
Q_OBJECT
public:
  MultiProbMapDisplay();
  ~MultiProbMapDisplay() override;

  void onInitialize() override;
  void reset() override;
  void update(float wall_dt, float ros_dt) override;

protected Q_SLOTS:
  void updateTopic() override;
  void updateDrawUnder();

protected:
  void onEnable() override;
  void onDisable() override;

  void processMessage(multi_map_server::msg::MultiOccupancyGrid::ConstSharedPtr msg) override;

  void clear();

  std::vector<Ogre::ManualObject *> manual_object_;
  std::vector<Ogre::TexturePtr> texture_;
  std::vector<Ogre::MaterialPtr> material_;

  bool loaded_;

  rviz_common::properties::Property * draw_under_property_;

  multi_map_server::msg::MultiOccupancyGrid::ConstSharedPtr updated_map_;
  multi_map_server::msg::MultiOccupancyGrid::ConstSharedPtr current_map_;
  std::mutex mutex_;
  bool new_map_;
};

}  // namespace rviz_plugins

#endif
