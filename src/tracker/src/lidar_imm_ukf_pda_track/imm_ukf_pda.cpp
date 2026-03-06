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


#include "imm_ukf_pda.h"

ImmUkfPda::ImmUkfPda()
  : Node("imm_ukf_pda_tracker"),
    target_id_(0),  // assign unique ukf_id_ to each tracking targets
    init_(false),
    frame_count_(0),
    has_subscribed_vectormap_(false)
{
  this->declare_parameter("tracking_frame", "world");
  tracking_frame_ = this->get_parameter("tracking_frame").as_string();
  RCLCPP_INFO(this->get_logger(), "tracker:: tracker_frame: %s",tracking_frame_.c_str());


  this->declare_parameter("life_time_thres", 8);
  life_time_thres_ = this->get_parameter("life_time_thres").as_int();
  RCLCPP_INFO(this->get_logger(), "tracker:: life_time_thres: %f",life_time_thres_);


  this->declare_parameter("gating_thres", 9.22);
  gating_thres_ = this->get_parameter("gating_thres").as_double();
  RCLCPP_INFO(this->get_logger(), "tracker:: gating_thres: %f",gating_thres_);

  this->declare_parameter("gate_probability", 0.99);
  gate_probability_ = this->get_parameter("gate_probability").as_double();
  RCLCPP_INFO(this->get_logger(), "tracker:: gate_probability: %f",gate_probability_);

  this->declare_parameter("detection_probability", 0.9);
  detection_probability_ = this->get_parameter("detection_probability").as_double();
  RCLCPP_INFO(this->get_logger(), "tracker:: detection_probability: %f",detection_probability_);

  this->declare_parameter("static_velocity_thres", 0.5);
  static_velocity_thres_ = this->get_parameter("static_velocity_thres").as_double();
  RCLCPP_INFO(this->get_logger(), "tracker:: static_velocity_thres: %f",static_velocity_thres_);

  this->declare_parameter("static_velocity_history_thres", 3);
  static_num_history_thres_ = this->get_parameter("static_velocity_history_thres").as_int();
  RCLCPP_INFO(this->get_logger(), "tracker:: static_num_history_thres: %f",static_num_history_thres_);

  this->declare_parameter("prevent_explosion_thres", 1000.0);
  prevent_explosion_thres_ = this->get_parameter("prevent_explosion_thres").as_double();
  RCLCPP_INFO(this->get_logger(), "tracker:: prevent_explosion_thres: %f",prevent_explosion_thres_);

  this->declare_parameter("merge_distance_threshold", 0.5);
  merge_distance_threshold_ = this->get_parameter("merge_distance_threshold").as_double();
  RCLCPP_INFO(this->get_logger(), "tracker:: merge_distance_threshold: %f",merge_distance_threshold_);

  this->declare_parameter("use_sukf", false);
  use_sukf_ = this->get_parameter("use_sukf").as_bool();

  // for vectormap assisted tracking
  this->declare_parameter("use_vectormap", false);
  use_vectormap_ = this->get_parameter("use_vectormap").as_bool();

  this->declare_parameter("lane_direction_chi_thres", 2.71);
  lane_direction_chi_thres_ = this->get_parameter("lane_direction_chi_thres").as_double();

  this->declare_parameter("nearest_lane_distance_thres", 1.0);
  nearest_lane_distance_thres_ = this->get_parameter("nearest_lane_distance_thres").as_double();

  this->declare_parameter("vectormap_frame", "map");
  vectormap_frame_ = this->get_parameter("vectormap_frame").as_string();

  // rosparam for benchmark
  this->declare_parameter("is_benchmark", false);
  is_benchmark_ = this->get_parameter("is_benchmark").as_bool();

  this->declare_parameter("kitti_data_dir", "");
  kitti_data_dir_ = this->get_parameter("kitti_data_dir").as_string();

  std::cout << "=====================================" << std::endl;

  if (is_benchmark_)
  {
    result_file_path_ = kitti_data_dir_ + "benchmark_results.txt";
    std::remove(result_file_path_.c_str());
  }

  // Initialize TF2
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

void ImmUkfPda::run()
{
  // 新增 hric_msgs 订阅
  sub_hric_object_array_ = this->create_subscription<hric_msgs::msg::ObjectArray>(
    "/polygon_array", 10,
    std::bind(&ImmUkfPda::PercetionOccCallback, this, std::placeholders::_1));
  sub_loc_pose_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/hric/loc/pose", 10,
    std::bind(&ImmUkfPda::LocPoseCallback, this, std::placeholders::_1));
  
  // 发布tracking结果，用于显示和predict
  pub_object_array_ = this->create_publisher<autoware_tracker::msg::DetectedObjectArray>(
    "/autoware_tracker/tracker/objects", 10);

  // 添加 3 秒定时器
  timer_ = this->create_wall_timer(
    std::chrono::seconds(3),
    std::bind(&ImmUkfPda::timerCallback, this));


  // no msgs
  // sub_detected_array_ = this->create_subscription<autoware_tracker::msg::DetectedObjectArray>(
  //   "autoware_tracker/cluster/objects", 10,
  //   std::bind(&ImmUkfPda::callback, this, std::placeholders::_1));

  if (use_vectormap_)
  {
    // vmap_.subscribe(private_nh_, vector_map::Category::POINT |
    //                              vector_map::Category::NODE  |
    //                              vector_map::Category::LANE, 1);
  }
}

void ImmUkfPda::PercetionOccCallback(const hric_msgs::msg::ObjectArray::SharedPtr input)
{
  input_header_ = input->header;

  // 可选：打印调试信息
  static rclcpp::Time last_log_time_ = this->now();
  rclcpp::Time current_time = this->now();
  double time_diff = (current_time - last_log_time_).seconds();

  std::cout << "Received Center Points Polygon Array..." << std::endl;
  // 获取ego pose
  // local2global_ = input->egopose;

  // 需要将 hric_msgs 转换为 autoware_tracker 消息类型
  autoware_tracker::msg::DetectedObjectArray transformed_input;
  autoware_tracker::msg::DetectedObjectArray transformed_input_global;
  autoware_tracker::msg::DetectedObjectArray detected_objects_output;
  
  // 消息类型转换:
  // 1. 转换为 autoware_tracker::msg::DetectedObjectArray
  // 2. 计算出polygon的中心点
  // 3. 计算出polygon的boundingbox，即 l w h;在base_link坐标系下
  // 4. 计算出polygon的boundingbox的角度
  convertHricToDetectedObject(*input, transformed_input);
  
  // 转换到全局坐标系下
  // 1. 根据pose ego，将local转到global
  // transformPoseToGlobal(transformed_input, transformed_input);
  
  if(time_diff > 2)
  {
    RCLCPP_INFO(this->get_logger(), "Received Center Points Polygon Array...");
    std::cout << "*******" << std::endl;
    for (auto const &object: transformed_input.objects)
    {
       std::cout << "object id: " << object.id << std::endl;
       std::cout << "object pose: " << object.pose.position.x << ", " << object.pose.position.y << ", " << object.pose.position.z << std::endl;
       std::cout << "object size: " << object.dimensions.x << ", " << object.dimensions.y << ", " << object.dimensions.z << std::endl;
       std::cout << "|||||" << std::endl;
       for (auto const &point: object.convex_hull.polygon.points)
       {
         std::cout << "point: " << point.x << ", " << point.y << ", " << point.z << std::endl;
       }
       std::cout << std::endl;
    }
    std::cout << "******" << std::endl;
    std::cout << std::endl; 
    last_log_time_ = current_time;
  }
  
  // 2. 轨迹跟踪
  tracker(transformed_input, detected_objects_output);
  
  // 3. 根据pose 将 global 转到 local
  // transformPoseToLocal(detected_objects_output);
  
  // 4. 添加valid字段
  for (auto &object: detected_objects_output.objects)
  {
     object.valid = true;
  }

  // if(time_diff > 2)
  // {
  //   RCLCPP_INFO(this->get_logger(), "tracked Polygon Array...");
  //   std::cout << "=========" << std::endl;
  //   for (auto &object: detected_objects_output.objects)
  //   {
  //      std::cout << "object id: " << object.id << std::endl;
  //      std::cout << "object pose: " << object.pose.position.x << ", " << object.pose.position.y << ", " << object.pose.position.z << std::endl;
  //      std::cout << "|||||" << std::endl;
  //      for (auto const &point: object.convex_hull.polygon.points)
  //      {
  //        std::cout << "point: " << point.x << ", " << point.y << ", " << point.z << std::endl;
  //      }
  //      std::cout << std::endl;
  //   }
  //   std::cout << "=========" << std::endl;
  //     std::cout << std::endl;
  //   last_log_time_ = current_time;          
  // }


  // 发布 用于显示
  pub_object_array_->publish(detected_objects_output);


  if (is_benchmark_)
  {
    dumpResultText(detected_objects_output);
  }
}
void ImmUkfPda::timerCallback()
{
  RCLCPP_INFO(this->get_logger(), "Current time: %ld.%ld", 
              this->now().seconds(), this->now().nanoseconds());
}

void ImmUkfPda::LocPoseCallback(const nav_msgs::msg::Odometry::SharedPtr input)
{
  // 从 Odometry 消息中解析出 TransformStamped
  local2global_.header = input->header;
  local2global_.child_frame_id = input->child_frame_id;
  local2global_.transform.translation.x = input->pose.pose.position.x;
  local2global_.transform.translation.y = input->pose.pose.position.y;
  local2global_.transform.translation.z = input->pose.pose.position.z;
  local2global_.transform.rotation = input->pose.pose.orientation;
  
  // 可选：打印调试信息
  static rclcpp::Time last_log_time_ = this->now();
  rclcpp::Time current_time = this->now();
  double time_diff = (current_time - last_log_time_).seconds();
  if(time_diff > 2)
  {
    RCLCPP_INFO(this->get_logger(), "Received loc_pose: x=%.2f, y=%.2f, z=%.2f",
              input->pose.pose.position.x, input->pose.pose.position.y, input->pose.pose.position.z);
  
    last_log_time_ = current_time;          
  }
}



void ImmUkfPda::transformPoseToGlobal(const autoware_tracker::msg::DetectedObjectArray& input,
                                      autoware_tracker::msg::DetectedObjectArray& transformed_input)
{
  transformed_input.header = input_header_;
  for (auto const &object: input.objects)
  {

    // 将pose转换到全局坐标系下
    geometry_msgs::msg::Pose out_pose = getTransformedPose(object.pose, local2global_);

    autoware_tracker::msg::DetectedObject dd;
    dd = object;
    dd.header = input.header;
    dd.pose = object.pose;

    // 将polygon转换到全局坐标系下
    // for(int i = 0; i< dd.convex_hull.polygon.points.size(); i++)
    // {
    //   geometry_msgs::msg::Pose polygon_point;
    //   polygon_point.position.x = dd.convex_hull.polygon.points[i].x;
    //   polygon_point.position.y = dd.convex_hull.polygon.points[i].y;
    //   polygon_point.position.z = dd.convex_hull.polygon.points[i].z;
    //   geometry_msgs::msg::Pose tmp_point = getTransformedPose(polygon_point, local2global_);
    //   dd.convex_hull.polygon.points[i].x = tmp_point.position.x;
    //   dd.convex_hull.polygon.points[i].y = tmp_point.position.y;
    //   dd.convex_hull.polygon.points[i].z = tmp_point.position.z;
    // }

    transformed_input.objects.push_back(dd);
  }
}

void ImmUkfPda::transformPoseToLocal(autoware_tracker::msg::DetectedObjectArray& detected_objects_output)
{
  detected_objects_output.header = input_header_;


  // 使用 tf2 库直接求逆变换
  // geometry_msgs::msg::TransformStamped global2local = local2global_;
  // global2local.transform = tf2::transformInverse(local2global_.transform);

  geometry_msgs::msg::TransformStamped global2local;

  tf2::Transform tf_local2global;
  tf2::fromMsg(local2global_.transform, tf_local2global);
  tf2::Transform tf_global2local = tf_local2global.inverse();

  global2local.header = local2global_.header;
  global2local.child_frame_id = local2global_.child_frame_id;
  global2local.transform = tf2::toMsg(tf_global2local);
  
  // global2local.transform.translation.x = -local2global_.transform.translation.x;
  // global2local.transform.translation.y = -local2global_.transform.translation.y;
  // global2local.transform.translation.z = -local2global_.transform.translation.z;
  // global2local.transform.rotation = local2global_.transform.rotation;
  // global2local.transform.rotation.w = -global2local.transform.rotation.w;

  for (auto& object : detected_objects_output.objects)
  {
    // 将pose转换到 局部坐标系下
    geometry_msgs::msg::Pose out_pose = getTransformedPose(object.pose, global2local);
    object.header = input_header_;
    object.pose = out_pose;

    // 将polygon转换到局部坐标系下
    // for(int i = 0; i < object.convex_hull.polygon.points.size(); i++)
    // {
    //   geometry_msgs::msg::Pose polygon_point;
    //   polygon_point.position.x = object.convex_hull.polygon.points[i].x;
    //   polygon_point.position.y = object.convex_hull.polygon.points[i].y;
    //   polygon_point.position.z = object.convex_hull.polygon.points[i].z;
    //   geometry_msgs::msg::Pose tmp_point = getTransformedPose(polygon_point, global2local);
    //   object.convex_hull.polygon.points[i].x = tmp_point.position.x;
    //   object.convex_hull.polygon.points[i].y = tmp_point.position.y;
    //   object.convex_hull.polygon.points[i].z = tmp_point.position.z;
    // }
  }
}

geometry_msgs::msg::Pose ImmUkfPda::getTransformedPose(const geometry_msgs::msg::Pose& in_pose,
                                                  const geometry_msgs::msg::TransformStamped& tf_stamp)
{
  geometry_msgs::msg::PoseStamped pose_in, pose_out;
  pose_in.pose = in_pose;
  tf2::doTransform(pose_in, pose_out, tf_stamp);
  return pose_out.pose;
}

void ImmUkfPda::measurementValidation(const autoware_tracker::msg::DetectedObjectArray& input, UKF& target,
                                      const bool second_init, const Eigen::VectorXd& max_det_z,
                                      const Eigen::MatrixXd& max_det_s,
                                      std::vector<autoware_tracker::msg::DetectedObject>& object_vec,
                                      std::vector<bool>& matching_vec)
{
  // alert: different from original imm-pda filter, here picking up most likely measurement
  // if making it allows to have more than one measurement, you will see non semipositive definite covariance
  bool exists_smallest_nis_object = false;
  double smallest_nis = std::numeric_limits<double>::max();
  int smallest_nis_ind = 0;
  for (size_t i = 0; i < input.objects.size(); i++)
  {
    double x = input.objects[i].pose.position.x;
    double y = input.objects[i].pose.position.y;

    Eigen::VectorXd meas = Eigen::VectorXd(2);
    meas << x, y;

    Eigen::VectorXd diff = meas - max_det_z;
    double nis = diff.transpose() * max_det_s.inverse() * diff;

    if (nis < gating_thres_)
    {
      if (nis < smallest_nis)
      {
        smallest_nis = nis;
        target.object_ = input.objects[i];
        smallest_nis_ind = i;
        exists_smallest_nis_object = true;
      }
    }
  }
  if (exists_smallest_nis_object)
  {
    matching_vec[smallest_nis_ind] = true;
    if (use_vectormap_ && has_subscribed_vectormap_)
    {
      autoware_tracker::msg::DetectedObject direction_updated_object;
      bool use_direction_meas =
          updateDirection(smallest_nis, target.object_, direction_updated_object, target);
      if (use_direction_meas)
      {
        object_vec.push_back(direction_updated_object);
      }
      else
      {
        object_vec.push_back(target.object_);
      }
    }
    else
    {
      object_vec.push_back(target.object_);
    }
  }
}

bool ImmUkfPda::updateDirection(const double smallest_nis, const autoware_tracker::msg::DetectedObject& in_object,
                                    autoware_tracker::msg::DetectedObject& out_object, UKF& target)
{
  bool use_lane_direction = false;
  target.is_direction_cv_available_ = false;
  target.is_direction_ctrv_available_ = false;
  bool get_lane_success = storeObjectWithNearestLaneDirection(in_object, out_object);
  if (!get_lane_success)
  {
    return use_lane_direction;
  }
  target.checkLaneDirectionAvailability(out_object, lane_direction_chi_thres_, use_sukf_);
  if (target.is_direction_cv_available_ || target.is_direction_ctrv_available_)
  {
    use_lane_direction = true;
  }
  return use_lane_direction;
}

bool ImmUkfPda::storeObjectWithNearestLaneDirection(const autoware_tracker::msg::DetectedObject& in_object,
                                                 autoware_tracker::msg::DetectedObject& out_object)
{
  geometry_msgs::msg::Pose lane_frame_pose = getTransformedPose(in_object.pose, tracking_frame2lane_frame_);
  double min_dist = std::numeric_limits<double>::max();

  double min_yaw = 0;
  // for (auto const& lane : lanes_)
  // {
  //   vector_map_msgs::Node node = vmap_.findByKey(vector_map::Key<vector_map_msgs::Node>(lane.bnid));
  //   vector_map_msgs::Point point = vmap_.findByKey(vector_map::Key<vector_map_msgs::Point>(node.pid));
  //   double distance = std::sqrt(std::pow(point.bx - lane_frame_pose.position.y, 2) +
  //                               std::pow(point.ly - lane_frame_pose.position.x, 2));
  //   if (distance < min_dist)
  //   {
  //     min_dist = distance;
  //     vector_map_msgs::Node front_node = vmap_.findByKey(vector_map::Key<vector_map_msgs::Node>(lane.fnid));
  //     vector_map_msgs::Point front_point = vmap_.findByKey(vector_map::Key<vector_map_msgs::Point>(front_node.pid));
  //     min_yaw = std::atan2((front_point.bx - point.bx), (front_point.ly - point.ly));
  //   }
  // }

  bool success = false;
  if (min_dist < nearest_lane_distance_thres_)
  {
    success = true;
  }
  else
  {
    return success;
  }

  // map yaw in rotation matrix representation
  tf2::Quaternion map_quat;
  map_quat.setRPY(0, 0, min_yaw);
  tf2::Matrix3x3 map_matrix(map_quat);

  // vectormap_frame to tracking_frame rotation matrix
  tf2::Quaternion rotation_quat(
    lane_frame2tracking_frame_.transform.rotation.x,
    lane_frame2tracking_frame_.transform.rotation.y,
    lane_frame2tracking_frame_.transform.rotation.z,
    lane_frame2tracking_frame_.transform.rotation.w);
  tf2::Matrix3x3 rotation_matrix(rotation_quat);

  // rotated yaw in matrix representation
  tf2::Matrix3x3 rotated_matrix = rotation_matrix * map_matrix;
  double roll, pitch, yaw;
  rotated_matrix.getRPY(roll, pitch, yaw);

  out_object = in_object;
  out_object.angle = yaw;
  return success;
}

void ImmUkfPda::updateTargetWithAssociatedObject(const std::vector<autoware_tracker::msg::DetectedObject>& object_vec,
                                                 UKF& target)
{
  target.lifetime_++;
  if (!target.object_.label.empty() && target.object_.label !="unknown")
  {
    target.label_ = target.object_.label;
  }
  updateTrackingNum(object_vec, target);
  if (target.tracking_num_ == TrackingState::Stable || target.tracking_num_ == TrackingState::Occlusion)
  {
    target.is_stable_ = true;
  }
}

void ImmUkfPda::updateBehaviorState(const UKF& target, const bool use_sukf, autoware_tracker::msg::DetectedObject& object)
{
  if(use_sukf)
  {
    object.behavior_state = MotionModel::CTRV;
  }
  else if (target.mode_prob_cv_ > target.mode_prob_ctrv_ && target.mode_prob_cv_ > target.mode_prob_rm_)
  {
    object.behavior_state = MotionModel::CV;
  }
  else if (target.mode_prob_ctrv_ > target.mode_prob_cv_ && target.mode_prob_ctrv_ > target.mode_prob_rm_)
  {
    object.behavior_state = MotionModel::CTRV;
  }
  else
  {
    object.behavior_state = MotionModel::RM;
  }
}

void ImmUkfPda::initTracker(const autoware_tracker::msg::DetectedObjectArray& input, double timestamp)
{
  for (size_t i = 0; i < input.objects.size(); i++)
  {
    double px = input.objects[i].pose.position.x;
    double py = input.objects[i].pose.position.y;
    Eigen::VectorXd init_meas = Eigen::VectorXd(2);
    init_meas << px, py;

    UKF ukf;
    ukf.initialize(init_meas, timestamp, target_id_);
    targets_.push_back(ukf);
    target_id_++;
  }
  timestamp_ = timestamp;
  init_ = true;
}

void ImmUkfPda::secondInit(UKF& target, const std::vector<autoware_tracker::msg::DetectedObject>& object_vec, double dt)
{
  if (object_vec.size() == 0)
  {
    target.tracking_num_ = TrackingState::Die;
    return;
  }
  // record init measurement for env classification
  target.init_meas_ << target.x_merge_(0), target.x_merge_(1);

  // state update
  double target_x = object_vec[0].pose.position.x;
  double target_y = object_vec[0].pose.position.y;
  double target_diff_x = target_x - target.x_merge_(0);
  double target_diff_y = target_y - target.x_merge_(1);
  double target_yaw = atan2(target_diff_y, target_diff_x);
  double dist = sqrt(target_diff_x * target_diff_x + target_diff_y * target_diff_y);
  double target_v = dist / dt;

  while (target_yaw > M_PI)
    target_yaw -= 2. * M_PI;
  while (target_yaw < -M_PI)
    target_yaw += 2. * M_PI;

  target.x_merge_(0) = target.x_cv_(0) = target.x_ctrv_(0) = target.x_rm_(0) = target_x;
  target.x_merge_(1) = target.x_cv_(1) = target.x_ctrv_(1) = target.x_rm_(1) = target_y;
  target.x_merge_(2) = target.x_cv_(2) = target.x_ctrv_(2) = target.x_rm_(2) = target_v;
  target.x_merge_(3) = target.x_cv_(3) = target.x_ctrv_(3) = target.x_rm_(3) = target_yaw;

  target.tracking_num_++;
  return;
}

void ImmUkfPda::updateTrackingNum(const std::vector<autoware_tracker::msg::DetectedObject>& object_vec, UKF& target)
{
  if (object_vec.size() > 0)
  {
    if (target.tracking_num_ < TrackingState::Stable)
    {
      target.tracking_num_++;
    }
    else if (target.tracking_num_ == TrackingState::Stable)
    {
      target.tracking_num_ = TrackingState::Stable;
    }
    else if (target.tracking_num_ >= TrackingState::Stable && target.tracking_num_ < TrackingState::Lost)
    {
      target.tracking_num_ = TrackingState::Stable;
    }
    else if (target.tracking_num_ == TrackingState::Lost)
    {
      target.tracking_num_ = TrackingState::Die;
    }
  }
  else
  {
    if (target.tracking_num_ < TrackingState::Stable)
    {
      target.tracking_num_ = TrackingState::Die;
    }
    else if (target.tracking_num_ >= TrackingState::Stable && target.tracking_num_ < TrackingState::Lost)
    {
      target.tracking_num_++;
    }
    else if (target.tracking_num_ == TrackingState::Lost)
    {
      target.tracking_num_ = TrackingState::Die;
    }
  }

  return;
}

bool ImmUkfPda::probabilisticDataAssociation(const autoware_tracker::msg::DetectedObjectArray& input, const double dt,
                                             std::vector<bool>& matching_vec,
                                             std::vector<autoware_tracker::msg::DetectedObject>& object_vec, UKF& target)
{
  double det_s = 0;
  Eigen::VectorXd max_det_z;
  Eigen::MatrixXd max_det_s;
  bool success = true;

  if (use_sukf_)
  {
    max_det_z = target.z_pred_ctrv_;
    max_det_s = target.s_ctrv_;
    det_s = max_det_s.determinant();
  }
  else
  {
    // find maxDetS associated with predZ
    target.findMaxZandS(max_det_z, max_det_s);
    det_s = max_det_s.determinant();
  }

  // prevent ukf not to explode
  if (std::isnan(det_s) || det_s > prevent_explosion_thres_)
  {
    target.tracking_num_ = TrackingState::Die;
    success = false;
    return success;
  }

  bool is_second_init;
  if (target.tracking_num_ == TrackingState::Init)
  {
    is_second_init = true;
  }
  else
  {
    is_second_init = false;
  }

  // measurement gating
  measurementValidation(input, target, is_second_init, max_det_z, max_det_s, object_vec, matching_vec);

  // second detection for a target: update v and yaw
  if (is_second_init)
  {
    secondInit(target, object_vec, dt);
    success = false;
    return success;
  }

  updateTargetWithAssociatedObject(object_vec, target);

  if (target.tracking_num_ == TrackingState::Die)
  {
    success = false;
    return success;
  }
  return success;
}

void ImmUkfPda::makeNewTargets(const double timestamp, const autoware_tracker::msg::DetectedObjectArray& input,
                               const std::vector<bool>& matching_vec)
{
  for (size_t i = 0; i < input.objects.size(); i++)
  {
    if (matching_vec[i] == false)
    {
      double px = input.objects[i].pose.position.x;
      double py = input.objects[i].pose.position.y;
      Eigen::VectorXd init_meas = Eigen::VectorXd(2);
      init_meas << px, py;

      UKF ukf;
      ukf.initialize(init_meas, timestamp, target_id_);
      ukf.object_ = input.objects[i];
      targets_.push_back(ukf);
      target_id_++;
    }
  }
}

void ImmUkfPda::staticClassification()
{
  for (size_t i = 0; i < targets_.size(); i++)
  {
    // targets_[i].x_merge_(2) is referred for estimated velocity
    double current_velocity = std::abs(targets_[i].x_merge_(2));
    targets_[i].vel_history_.push_back(current_velocity);
    if (targets_[i].tracking_num_ == TrackingState::Stable && targets_[i].lifetime_ > life_time_thres_)
    {
      int index = 0;
      double sum_vel = 0;
      double avg_vel = 0;
      for (auto rit = targets_[i].vel_history_.rbegin(); index < static_num_history_thres_; ++rit)
      {
        index++;
        sum_vel += *rit;
      }
      avg_vel = double(sum_vel / static_num_history_thres_);

      if(avg_vel < static_velocity_thres_ && current_velocity < static_velocity_thres_)
      {
        targets_[i].is_static_ = true;
      }
    }
  }
}

bool
ImmUkfPda::arePointsClose(const geometry_msgs::msg::Point& in_point_a,
                                const geometry_msgs::msg::Point& in_point_b,
                                float in_radius)
{
  return (fabs(in_point_a.x - in_point_b.x) <= in_radius) && (fabs(in_point_a.y - in_point_b.y) <= in_radius);
}

bool
ImmUkfPda::arePointsEqual(const geometry_msgs::msg::Point& in_point_a,
                               const geometry_msgs::msg::Point& in_point_b)
{
  return arePointsClose(in_point_a, in_point_b, CENTROID_DISTANCE);
}

bool
ImmUkfPda::isPointInPool(const std::vector<geometry_msgs::msg::Point>& in_pool,
                          const geometry_msgs::msg::Point& in_point)
{
  for(size_t j=0; j<in_pool.size(); j++)
  {
    if (arePointsEqual(in_pool[j], in_point))
    {
      return true;
    }
  }
  return false;
}

autoware_tracker::msg::DetectedObjectArray
ImmUkfPda::removeRedundantObjects(const autoware_tracker::msg::DetectedObjectArray& in_detected_objects,
                            const std::vector<size_t> in_tracker_indices)
{
  if (in_detected_objects.objects.size() != in_tracker_indices.size())
    return in_detected_objects;

  autoware_tracker::msg::DetectedObjectArray resulting_objects;
  resulting_objects.header = in_detected_objects.header;

  std::vector<geometry_msgs::msg::Point> centroids;
  //create unique points
  for(size_t i=0; i<in_detected_objects.objects.size(); i++)
  {
    if(!isPointInPool(centroids, in_detected_objects.objects[i].pose.position))
    {
      centroids.push_back(in_detected_objects.objects[i].pose.position);
    }
  }
  //assign objects to the points
  std::vector<std::vector<size_t>> matching_objects(centroids.size());
  for(size_t k=0; k<in_detected_objects.objects.size(); k++)
  {
    const auto& object=in_detected_objects.objects[k];
    for(size_t i=0; i< centroids.size(); i++)
    {
      if (arePointsClose(object.pose.position, centroids[i], merge_distance_threshold_))
      {
        matching_objects[i].push_back(k);//store index of matched object to this point
      }
    }
  }
  //get oldest object on each point
  for(size_t i=0; i< matching_objects.size(); i++)
  {
    size_t oldest_object_index = 0;
    int oldest_lifespan = -1;
    std::string best_label;
    for(size_t j=0; j<matching_objects[i].size(); j++)
    {
      size_t current_index = matching_objects[i][j];
      int current_lifespan = targets_[in_tracker_indices[current_index]].lifetime_;
      if (current_lifespan > oldest_lifespan)
      {
        oldest_lifespan = current_lifespan;
        oldest_object_index = current_index;
      }
      if (!targets_[in_tracker_indices[current_index]].label_.empty() &&
        targets_[in_tracker_indices[current_index]].label_ != "unknown")
      {
        best_label = targets_[in_tracker_indices[current_index]].label_;
      }
    }
    // delete nearby targets except for the oldest target
    for(size_t j=0; j<matching_objects[i].size(); j++)
    {
      size_t current_index = matching_objects[i][j];
      if(current_index != oldest_object_index)
      {
        targets_[in_tracker_indices[current_index]].tracking_num_= TrackingState::Die;
      }
    }
    autoware_tracker::msg::DetectedObject best_object;
    best_object = in_detected_objects.objects[oldest_object_index];
    if (best_label != "unknown"
        && !best_label.empty())
    {
      best_object.label = best_label;
    }

    resulting_objects.objects.push_back(best_object);
  }

  return resulting_objects;

}

void ImmUkfPda::makeOutput(const autoware_tracker::msg::DetectedObjectArray& input,
                           const std::vector<bool> &matching_vec,
                           autoware_tracker::msg::DetectedObjectArray& detected_objects_output)
{
  autoware_tracker::msg::DetectedObjectArray tmp_objects;
  tmp_objects.header = input.header;
  std::vector<size_t> used_targets_indices;
  for (size_t i = 0; i < targets_.size(); i++)
  {

    double tx = targets_[i].x_merge_(0);
    double ty = targets_[i].x_merge_(1);

    double tv = targets_[i].x_merge_(2);
    double tyaw = targets_[i].x_merge_(3);
    double tyaw_rate = targets_[i].x_merge_(4);

    while (tyaw > M_PI)
      tyaw -= 2. * M_PI;
    while (tyaw < -M_PI)
      tyaw += 2. * M_PI;

    tf2::Quaternion q;
    q.setRPY(0, 0, tyaw);

    autoware_tracker::msg::DetectedObject dd;
    dd = targets_[i].object_;
    dd.id = targets_[i].ukf_id_;
    dd.velocity.linear.x = tv;
    dd.acceleration.linear.y = tyaw_rate;
    dd.velocity_reliable = targets_[i].is_stable_;
    dd.pose_reliable = targets_[i].is_stable_;


    if (!targets_[i].is_static_ && targets_[i].is_stable_)
    {
      // Aligh the longest side of dimentions with the estimated orientation
      if(targets_[i].object_.dimensions.x < targets_[i].object_.dimensions.y)
      {
        dd.dimensions.x = targets_[i].object_.dimensions.y;
        dd.dimensions.y = targets_[i].object_.dimensions.x;
      }

      dd.pose.position.x = tx;
      dd.pose.position.y = ty;

      if (!std::isnan(q[0]))
        dd.pose.orientation.x = q[0];
      if (!std::isnan(q[1]))
        dd.pose.orientation.y = q[1];
      if (!std::isnan(q[2]))
        dd.pose.orientation.z = q[2];
      if (!std::isnan(q[3]))
        dd.pose.orientation.w = q[3];
    }
    updateBehaviorState(targets_[i], use_sukf_, dd);

    if (targets_[i].is_stable_ || (targets_[i].tracking_num_ >= TrackingState::Init &&
                                   targets_[i].tracking_num_ < TrackingState::Stable))
    {
      tmp_objects.objects.push_back(dd);
      used_targets_indices.push_back(i);
    }
  }
  detected_objects_output = removeRedundantObjects(tmp_objects, used_targets_indices);
}

void ImmUkfPda::removeUnnecessaryTarget()
{
  std::vector<UKF> temp_targets;
  for (size_t i = 0; i < targets_.size(); i++)
  {
    if (targets_[i].tracking_num_ != TrackingState::Die)
    {
      temp_targets.push_back(targets_[i]);
    }
  }
  std::vector<UKF>().swap(targets_);
  targets_ = temp_targets;
}

void ImmUkfPda::dumpResultText(autoware_tracker::msg::DetectedObjectArray& detected_objects)
{
  std::ofstream outputfile(result_file_path_, std::ofstream::out | std::ofstream::app);
  for (size_t i = 0; i < detected_objects.objects.size(); i++)
  {
    tf2::Quaternion q(
      detected_objects.objects[i].pose.orientation.x,
      detected_objects.objects[i].pose.orientation.y,
      detected_objects.objects[i].pose.orientation.z,
      detected_objects.objects[i].pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);

    // KITTI tracking benchmark data format:
    // (frame_number,tracked_id, object type, truncation, occlusion, observation angle, x1,y1,x2,y2, h, w, l, cx, cy,
    // cz, yaw)
    // x1, y1, x2, y2 are for 2D bounding box.
    // h, w, l, are for height, width, length respectively
    // cx, cy, cz are for object centroid

    // Tracking benchmark is based on frame_number, tracked_id,
    // bounding box dimentions and object pose(centroid and orientation) from bird-eye view
    outputfile << std::to_string(frame_count_) << " " << std::to_string(detected_objects.objects[i].id) << " "
               << "Unknown"
               << " "
               << "-1"
               << " "
               << "-1"
               << " "
               << "-1"
               << " "
               << "-1 -1 -1 -1"
               << " " << std::to_string(detected_objects.objects[i].dimensions.x) << " "
               << std::to_string(detected_objects.objects[i].dimensions.y) << " "
               << "-1"
               << " " << std::to_string(detected_objects.objects[i].pose.position.x) << " "
               << std::to_string(detected_objects.objects[i].pose.position.y) << " "
               << "-1"
               << " " << std::to_string(yaw) << "\n";
  }
  frame_count_++;
}

void ImmUkfPda::tracker(const autoware_tracker::msg::DetectedObjectArray& input,
                        autoware_tracker::msg::DetectedObjectArray& detected_objects_output)
{
  double timestamp = rclcpp::Time(input.header.stamp).seconds();
  std::vector<bool> matching_vec(input.objects.size(), false);

  if (!init_)
  {
    initTracker(input, timestamp);
    makeOutput(input, matching_vec, detected_objects_output);
    return;
  }

  double dt = (timestamp - timestamp_);
  timestamp_ = timestamp;


  // start UKF process
  for (size_t i = 0; i < targets_.size(); i++)
  {
    targets_[i].is_stable_ = false;
    targets_[i].is_static_ = false;

    if (targets_[i].tracking_num_ == TrackingState::Die)
    {
      continue;
    }
    // prevent ukf not to explode
    if (targets_[i].p_merge_.determinant() > prevent_explosion_thres_ ||
        targets_[i].p_merge_(4, 4) > prevent_explosion_thres_)
    {
      targets_[i].tracking_num_ = TrackingState::Die;
      continue;
    }

    targets_[i].prediction(use_sukf_, has_subscribed_vectormap_, dt);

    std::vector<autoware_tracker::msg::DetectedObject> object_vec;
    bool success = probabilisticDataAssociation(input, dt, matching_vec, object_vec, targets_[i]);
    if (!success)
    {
      continue;
    }

    targets_[i].update(use_sukf_, detection_probability_, gate_probability_, gating_thres_, object_vec);
  }
  // end UKF process

  // making new ukf target for no data association objects
  makeNewTargets(timestamp, input, matching_vec);

  // static dynamic classification
  staticClassification();

  // making output for visualization
  makeOutput(input, matching_vec, detected_objects_output);

  // remove unnecessary ukf object
  removeUnnecessaryTarget();
}

void ImmUkfPda::convertHricToDetectedObject(
    const hric_msgs::msg::ObjectArray& hric_input,
    autoware_tracker::msg::DetectedObjectArray& detected_output)
{
  detected_output.header = hric_input.header;
  
  for (const auto& hric_obj : hric_input.objects)
  {
    autoware_tracker::msg::DetectedObject det_obj;
    det_obj.header = hric_input.header;
    // det_obj.id = hric_obj.id;
    det_obj.pose.position.x = hric_obj.position.x;
    det_obj.pose.position.y = hric_obj.position.y;
    det_obj.pose.position.z = hric_obj.position.z;
    det_obj.pose.orientation = hric_obj.orientation;
    det_obj.velocity = hric_obj.velocity;
    det_obj.dimensions = hric_obj.dimension;
    det_obj.convex_hull.header = hric_input.header;
    for(const auto& point : hric_obj.shape.points)
    {
      det_obj.convex_hull.polygon.points.push_back(point);
    }
    // 计算多边形中心位置
    geometry_msgs::msg::Point32 center;
    center = calculatePolygonCentroid(det_obj.convex_hull.polygon);
    det_obj.pose.position.x = center.x;
    det_obj.pose.position.y = center.y;
    det_obj.pose.position.z = center.z;
    
    // 计算多边形最小包络框
    double boundingbox_angle;
    det_obj.dimensions = calculateMinimumBoundingBox(det_obj.convex_hull.polygon, boundingbox_angle); 
    det_obj.angle = boundingbox_angle;

    det_obj.label = std::to_string(hric_obj.type);
    // 根据实际消息结构补充其他字段
    
    detected_output.objects.push_back(det_obj);
  }
}

void ImmUkfPda::callback(const autoware_tracker::msg::DetectedObjectArray::SharedPtr input)
{
  input_header_ = input->header;

  if(use_vectormap_)
  {
    // checkVectormapSubscription();
  }

  bool success = updateNecessaryTransform();
  if (!success)
  {
    RCLCPP_INFO(this->get_logger(), "Could not find coordinate transformation");
    return;
  }

  autoware_tracker::msg::DetectedObjectArray transformed_input;
  autoware_tracker::msg::DetectedObjectArray detected_objects_output;
  transformPoseToGlobal(*input, transformed_input);
  tracker(transformed_input, detected_objects_output);
  transformPoseToLocal(detected_objects_output);

  pub_object_array_->publish(detected_objects_output);

  if (is_benchmark_)
  {
    dumpResultText(detected_objects_output);
  }
}

bool ImmUkfPda::updateNecessaryTransform()
{
  bool success = true;
  try
  {
    // tf_buffer_->canTransform(tracking_frame_, input_header_.frame_id, tf2::TimePointZero, tf2::durationFromSec(1.0));
    // local2global_ = tf_buffer_->lookupTransform(tracking_frame_, input_header_.frame_id, tf2::TimePointZero);

    local2global_ = tf_buffer_->lookupTransform("base_link", "base_link", tf2::TimePointZero, tf2::durationFromSec(1.0));
  }
  catch (tf2::TransformException &ex)
  {
    RCLCPP_ERROR(this->get_logger(), "%s", ex.what());
    std::cout << "Tixiao" << std::endl;
    success = false;
  }
  if (use_vectormap_ && has_subscribed_vectormap_)
  {
    try
    {
      tracking_frame2lane_frame_ = tf_buffer_->lookupTransform(vectormap_frame_, tracking_frame_, tf2::TimePointZero, tf2::durationFromSec(1.0));
      lane_frame2tracking_frame_ = tf_buffer_->lookupTransform(tracking_frame_, vectormap_frame_, tf2::TimePointZero, tf2::durationFromSec(1.0));
    }
    catch (tf2::TransformException &ex)
    {
      RCLCPP_ERROR(this->get_logger(), "%s", ex.what());
    }
  }
  return success;
}


/**
 * @brief 计算 Polygon 多边形的几何中心点
 * @param polygon 输入的多边形（geometry_msgs/Polygon 类型）
 * @return 中心点坐标（geometry_msgs/Point32 类型）
 */
geometry_msgs::msg::Point32 ImmUkfPda::calculatePolygonCentroid(const geometry_msgs::msg::Polygon &polygon)
{
    geometry_msgs::msg::Point32 centroid;
    // 初始化中心点坐标为 0
    centroid.x = 0.0f;
    centroid.y = 0.0f;
    centroid.z = 0.0f;

    // 获取多边形顶点数量
    size_t point_count = polygon.points.size();
    
    // 处理空多边形（无顶点）
    if (point_count == 0) {
        RCLCPP_WARN(rclcpp::get_logger("polygon_centroid"), "Polygon has no points! Return (0,0,0)");
        return centroid;
    }

    // 累加所有顶点的 x/y/z 坐标
    for (const auto &point : polygon.points) {
        centroid.x += point.x;
        centroid.y += point.y;
        centroid.z += point.z;
    }

    // 计算平均值（几何中心）
    centroid.x /= point_count;
    centroid.y /= point_count;
    centroid.z /= point_count;

    return centroid;
}

geometry_msgs::msg::Vector3 ImmUkfPda::calculateMinimumBoundingBox(
    const geometry_msgs::msg::Polygon& polygon, double & angle)
{
  geometry_msgs::msg::Vector3 dimensions;
  dimensions.x = 0.0;  // length
  dimensions.y = 0.0;  // width
  dimensions.z = 0.0;  // height
  angle = 0.0;
  
  size_t point_count = polygon.points.size();
  if (point_count < 3)
  {
    RCLCPP_WARN(this->get_logger(), "Polygon has less than 3 points!");
    return dimensions;
  }
  
  // 1. 计算多边形中心
  geometry_msgs::msg::Point32 center = calculatePolygonCentroid(polygon);
  
  // 2. 计算协方差矩阵，用于 PCA 确定主方向
  double cov_xx = 0, cov_yy = 0, cov_xy = 0;
  
  for (const auto& point : polygon.points)
  {
    double dx = point.x - center.x;
    double dy = point.y - center.y;
    cov_xx += dx * dx;
    cov_yy += dy * dy;
    cov_xy += dx * dy;
  }
  
  cov_xx /= point_count;
  cov_yy /= point_count;
  cov_xy /= point_count;
  
  // 3. 计算主方向角度（特征向量方向）
  angle = 0.5 * atan2(2 * cov_xy, cov_xx - cov_yy);
  
  // 4. 构建旋转矩阵
  double cos_a = cos(angle);
  double sin_a = sin(angle);
  
  // 5. 将所有点旋转到主方向坐标系，计算边界
  double min_x = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double min_y = std::numeric_limits<double>::max();
  double max_y = std::numeric_limits<double>::lowest();
  double min_z = std::numeric_limits<double>::max();
  double max_z = std::numeric_limits<double>::lowest();
  
  for (const auto& point : polygon.points)
  {
    // 旋转到主方向坐标系
    double rotated_x = (point.x - center.x) * cos_a + (point.y - center.y) * sin_a;
    double rotated_y = -(point.x - center.x) * sin_a + (point.y - center.y) * cos_a;
    double rotated_z = point.z;
    
    min_x = std::min(min_x, rotated_x);
    max_x = std::max(max_x, rotated_x);
    min_y = std::min(min_y, rotated_y);
    max_y = std::max(max_y, rotated_y);
    min_z = std::min(min_z, rotated_z);
    max_z = std::max(max_z, rotated_z);
  }
  
  // 6. 计算长宽高
  dimensions.x = max_x - min_x;  // length
  dimensions.y = max_y - min_y;  // width
  dimensions.z = max_z - min_z;  // height
  
  // 7. 确保 length >= width（ convention）
  if (dimensions.x < dimensions.y)
  {
    std::swap(dimensions.x, dimensions.y);
  }
  
  return dimensions;
}