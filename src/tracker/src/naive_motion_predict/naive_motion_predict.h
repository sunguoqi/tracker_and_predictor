/*
 * Copyright 2018-2019 custom Foundation. All rights reserved.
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
 */

#ifndef NAIVE_MOTION_PREDICT_H
#define NAIVE_MOTION_PREDICT_H

#include <rclcpp/rclcpp.hpp>
#include <string.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <string>
#include <vector>

#include "autoware_tracker/msg/detected_object.hpp"
#include "autoware_tracker/msg/detected_object_array.hpp"
#include "autoware_tracker/msg/trajectory_point.hpp"

#include "hric_msgs/msg/object_array.hpp"
#include "hric_msgs/msg/object.hpp"

enum MotionModel : int {
  CV = 0,    // constant velocity
  CTRV = 1,  // constant turn rate and velocity
  RM = 2,    // random motion
};

class NaiveMotionPredict : public rclcpp::Node {
 private:
  // max prediction score
  const double MAX_PREDICTION_SCORE_;

  // ros publisher
  rclcpp::Publisher<autoware_tracker::msg::DetectedObjectArray>::SharedPtr predicted_objects_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr predicted_paths_pub_;

  rclcpp::Publisher<hric_msgs::msg::ObjectArray>::SharedPtr hric_predicted_objects_pub_;

  // ros Subscriber
  rclcpp::Subscription<autoware_tracker::msg::DetectedObjectArray>::SharedPtr detected_objects_sub_;
  std::chrono::time_point<std::chrono::system_clock> predict_start, predict_end;

  // prediction param
  double interval_sec_;
  int num_prediction_;
  double sensor_height_;
  double filter_out_close_object_threshold_;

  void objectsCallback(const autoware_tracker::msg::DetectedObjectArray::SharedPtr input);

  void initializeROSmarker(const std_msgs::msg::Header& header,
                           const geometry_msgs::msg::Point& position,
                           const int object_id, float object_width,
                           visualization_msgs::msg::Marker& predicted_line);

  void makePrediction(
      const autoware_tracker::msg::DetectedObject& object,
      std::vector<autoware_tracker::msg::DetectedObject>& predicted_objects,
      visualization_msgs::msg::Marker& predicted_line);

  autoware_tracker::msg::DetectedObject generatePredictedObject(
      const autoware_tracker::msg::DetectedObject& object);

  autoware_tracker::msg::DetectedObject moveConstantVelocity(
      const autoware_tracker::msg::DetectedObject& object);

  autoware_tracker::msg::DetectedObject moveConstantTurnRateVelocity(
      const autoware_tracker::msg::DetectedObject& object);

  double generateYawFromQuaternion(const geometry_msgs::msg::Quaternion& quaternion);

  bool isObjectValid(const autoware_tracker::msg::DetectedObject& in_object);

  geometry_msgs::msg::PolygonStamped getPredictedConvexHull(
      const geometry_msgs::msg::PolygonStamped& in_polygon, const double delta_x,
      const double delta_y);
  void ClearAllMarker();

   // 新增消息转换函数声明
  void convertToHricMessage(
    const autoware_tracker::msg::DetectedObjectArray& input,
    hric_msgs::msg::ObjectArray& output);

 public:
  NaiveMotionPredict();
  ~NaiveMotionPredict();
};

#endif  // NAIVE_MOTION_PREDICT_H
