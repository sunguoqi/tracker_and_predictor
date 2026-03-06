/*
 * Copyright 2018-2019 Autoware Foundation. All rights reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 ********************
 *  v1.0: amc-nu (abrahammonrroy@yahoo.com)
 */

#ifndef _VISUALIZEDETECTEDOBJECTS_H
#define _VISUALIZEDETECTEDOBJECTS_H

#include <vector>
#include <string>
#include <sstream>
#include <cmath>
#include <iomanip>

#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <std_msgs/msg/header.hpp>

#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "autoware_tracker/msg/detected_object.hpp"
#include "autoware_tracker/msg/detected_object_array.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#define __APP_NAME__ "visualize_detected_objects"

class VisualizeDetectedObjects : public rclcpp::Node
{
private:
  const double arrow_height_;
  const double label_height_;
  const double object_max_linear_size_ = 50.;
  double object_speed_threshold_;
  double arrow_speed_threshold_;
  double marker_display_duration_;

    // 新增成员变量
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_;  // 激光雷达点云订阅
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_lidar_base_link_;  // 转换后点云发布
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;  // TF 缓存
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;  // TF 监听器
  std::string target_frame_;  // 目标坐标系

  int marker_id_;

  std_msgs::msg::ColorRGBA label_color_, box_color_, hull_color_, arrow_color_, centroid_color_, model_color_;

  std::string input_topic_, ros_namespace_;


  rclcpp::Subscription<autoware_tracker::msg::DetectedObjectArray>::SharedPtr subscriber_detected_objects_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_markers_;

  // 新增回调函数声明
  void LidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr input);

  visualization_msgs::msg::MarkerArray ObjectsToLabels(const autoware_tracker::msg::DetectedObjectArray &in_objects);

  visualization_msgs::msg::MarkerArray ObjectsToArrows(const autoware_tracker::msg::DetectedObjectArray &in_objects);

  visualization_msgs::msg::MarkerArray ObjectsToBoxes(const autoware_tracker::msg::DetectedObjectArray &in_objects);

  visualization_msgs::msg::MarkerArray ObjectsToModels(const autoware_tracker::msg::DetectedObjectArray &in_objects);

  visualization_msgs::msg::MarkerArray ObjectsToHulls(const autoware_tracker::msg::DetectedObjectArray &in_objects);

  visualization_msgs::msg::MarkerArray ObjectsToCentroids(const autoware_tracker::msg::DetectedObjectArray &in_objects);

  std::string ColorToString(const std_msgs::msg::ColorRGBA &in_color);

  void DetectedObjectsCallback(const autoware_tracker::msg::DetectedObjectArray::SharedPtr in_objects);

  bool IsObjectValid(const autoware_tracker::msg::DetectedObject &in_object);

  float CheckColor(double value);

  float CheckAlpha(double value);

  std_msgs::msg::ColorRGBA ParseColor(const std::vector<double> &in_color);

public:
  VisualizeDetectedObjects();
};

#endif  // _VISUALIZEDETECTEDOBJECTS_H
