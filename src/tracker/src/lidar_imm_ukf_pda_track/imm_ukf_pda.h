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
 */

#ifndef OBJECT_TRACKING_IMM_UKF_JPDAF_H
#define OBJECT_TRACKING_IMM_UKF_JPDAF_H


#include <vector>
#include <chrono>
#include <stdio.h>


#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "tf2/transform_datatypes.h"  // 核心头文件：包含invertTransform
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

// #include <vector_map/vector_map.h>

#include "autoware_tracker/msg/detected_object.hpp"
#include "autoware_tracker/msg/detected_object_array.hpp"
#include "hric_msgs/msg/object_array.hpp"
#include <nav_msgs/msg/odometry.hpp>

#include "ukf.h"
#include "util.h"

class ImmUkfPda : public rclcpp::Node
{
private:
  int target_id_;
  bool init_;
  double timestamp_;

  std::vector<UKF> targets_;

  // probabilistic data association params
  double gating_thres_;
  double gate_probability_;
  double detection_probability_;

  // object association param
  int life_time_thres_;

  // static classification param
  double static_velocity_thres_;
  int static_num_history_thres_;

  // switch sukf and ImmUkfPda
  bool use_sukf_;

  // whether if benchmarking tracking result
  bool is_benchmark_;
  int frame_count_;
  std::string kitti_data_dir_;

  // for benchmark
  std::string result_file_path_;

  // prevent explode param for ukf
  double prevent_explosion_thres_;

  // for vectormap assisted tarcking
  bool use_vectormap_;
  bool has_subscribed_vectormap_;
  double lane_direction_chi_thres_;
  double nearest_lane_distance_thres_;
  std::string vectormap_frame_;
  // vector_map::VectorMap vmap_;
  // std::vector<vector_map_msgs::Lane> lanes_;

  double merge_distance_threshold_;
  const double CENTROID_DISTANCE = 0.2;//distance to consider centroids the same

  std::string input_topic_;
  std::string output_topic_;

  std::string tracking_frame_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  geometry_msgs::msg::TransformStamped local2global_;
  geometry_msgs::msg::TransformStamped tracking_frame2lane_frame_;
  geometry_msgs::msg::TransformStamped lane_frame2tracking_frame_;

  rclcpp::Subscription<autoware_tracker::msg::DetectedObjectArray>::SharedPtr sub_detected_array_;
  rclcpp::Publisher<autoware_tracker::msg::DetectedObjectArray>::SharedPtr pub_object_array_;
  // 添加成员变量
  rclcpp::Subscription<hric_msgs::msg::ObjectArray>::SharedPtr sub_hric_object_array_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_loc_pose_; 
  
  std_msgs::msg::Header input_header_;

  // 添加成员变量
  rclcpp::TimerBase::SharedPtr timer_;
  // 添加回调函数声明
  void timerCallback();
  // 添加回调函数声明
  void PercetionOccCallback(const hric_msgs::msg::ObjectArray::SharedPtr input);
  void convertHricToDetectedObject(  const hric_msgs::msg::ObjectArray& hric_input, autoware_tracker::msg::DetectedObjectArray& detected_output);
  geometry_msgs::msg::Vector3 calculateMinimumBoundingBox( const geometry_msgs::msg::Polygon& polygon, double & angle);
  void LocPoseCallback(const nav_msgs::msg::Odometry::SharedPtr input);

  void callback(const autoware_tracker::msg::DetectedObjectArray::SharedPtr input);

  geometry_msgs::msg::Point32 calculatePolygonCentroid(const geometry_msgs::msg::Polygon &polygon);

  void transformPoseToGlobal(const autoware_tracker::msg::DetectedObjectArray& input,
                             autoware_tracker::msg::DetectedObjectArray& transformed_input);
  void transformPoseToLocal(autoware_tracker::msg::DetectedObjectArray& detected_objects_output);

  geometry_msgs::msg::Pose getTransformedPose(const geometry_msgs::msg::Pose& in_pose,
                                                const geometry_msgs::msg::TransformStamped& tf_stamp);

  bool updateNecessaryTransform();

  void measurementValidation(const autoware_tracker::msg::DetectedObjectArray& input, UKF& target, const bool second_init,
                             const Eigen::VectorXd& max_det_z, const Eigen::MatrixXd& max_det_s,
                             std::vector<autoware_tracker::msg::DetectedObject>& object_vec, std::vector<bool>& matching_vec);
  autoware_tracker::msg::DetectedObject getNearestObject(UKF& target,
                                                 const std::vector<autoware_tracker::msg::DetectedObject>& object_vec);
  void updateBehaviorState(const UKF& target, const bool use_sukf, autoware_tracker::msg::DetectedObject& object);

  void initTracker(const autoware_tracker::msg::DetectedObjectArray& input, double timestamp);
  void secondInit(UKF& target, const std::vector<autoware_tracker::msg::DetectedObject>& object_vec, double dt);

  void updateTrackingNum(const std::vector<autoware_tracker::msg::DetectedObject>& object_vec, UKF& target);

  bool probabilisticDataAssociation(const autoware_tracker::msg::DetectedObjectArray& input, const double dt,
                                    std::vector<bool>& matching_vec,
                                    std::vector<autoware_tracker::msg::DetectedObject>& object_vec, UKF& target);
  void makeNewTargets(const double timestamp, const autoware_tracker::msg::DetectedObjectArray& input,
                      const std::vector<bool>& matching_vec);

  void staticClassification();

  void makeOutput(const autoware_tracker::msg::DetectedObjectArray& input,
                  const std::vector<bool>& matching_vec,
                  autoware_tracker::msg::DetectedObjectArray& detected_objects_output);

  void removeUnnecessaryTarget();

  void dumpResultText(autoware_tracker::msg::DetectedObjectArray& detected_objects);

  void tracker(const autoware_tracker::msg::DetectedObjectArray& transformed_input,
               autoware_tracker::msg::DetectedObjectArray& detected_objects_output);

  bool updateDirection(const double smallest_nis, const autoware_tracker::msg::DetectedObject& in_object,
                           autoware_tracker::msg::DetectedObject& out_object, UKF& target);

  bool storeObjectWithNearestLaneDirection(const autoware_tracker::msg::DetectedObject& in_object,
                                      autoware_tracker::msg::DetectedObject& out_object);

  void checkVectormapSubscription();

  autoware_tracker::msg::DetectedObjectArray
  removeRedundantObjects(const autoware_tracker::msg::DetectedObjectArray& in_detected_objects,
                         const std::vector<size_t> in_tracker_indices);

  autoware_tracker::msg::DetectedObjectArray
  forwardNonMatchedObject(const autoware_tracker::msg::DetectedObjectArray& tmp_objects,
                          const autoware_tracker::msg::DetectedObjectArray&  input,
                          const std::vector<bool>& matching_vec);

  bool
  arePointsClose(const geometry_msgs::msg::Point& in_point_a,
                 const geometry_msgs::msg::Point& in_point_b,
                 float in_radius);

  bool
  arePointsEqual(const geometry_msgs::msg::Point& in_point_a,
                 const geometry_msgs::msg::Point& in_point_b);

  bool
  isPointInPool(const std::vector<geometry_msgs::msg::Point>& in_pool,
                const geometry_msgs::msg::Point& in_point);

  void updateTargetWithAssociatedObject(const std::vector<autoware_tracker::msg::DetectedObject>& object_vec,
                                        UKF& target);

public:
  ImmUkfPda();
  void run();
};

#endif /* OBJECT_TRACKING_IMM_UKF_JPDAF_H */
