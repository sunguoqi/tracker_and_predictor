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

#include "naive_motion_predict.h"

NaiveMotionPredict::NaiveMotionPredict()
    : Node("naive_motion_predict"), MAX_PREDICTION_SCORE_(1.0) {
  this->declare_parameter("interval_sec", 0.1);
  this->declare_parameter("num_prediction", 10);
  this->declare_parameter("sensor_height_", 2.0);
  this->declare_parameter("filter_out_close_object_threshold", 1.5);

  this->get_parameter("interval_sec", interval_sec_);
  this->get_parameter("num_prediction", num_prediction_);
  this->get_parameter("sensor_height_", sensor_height_);
  this->get_parameter("filter_out_close_object_threshold", filter_out_close_object_threshold_);
  RCLCPP_INFO(this->get_logger(), "NaiveMotionPredict :: interval_sec : %f", interval_sec_);
  RCLCPP_INFO(this->get_logger(), "NaiveMotionPredict :: num_prediction : %d", num_prediction_);
  RCLCPP_INFO(this->get_logger(), "NaiveMotionPredict :: sensor_height_ : %f", sensor_height_);
  RCLCPP_INFO(this->get_logger(), "NaiveMotionPredict :: filter_out_close_object_threshold : %f", filter_out_close_object_threshold_);

  std::cout << "=====================================" << std::endl;
  
  //  订阅tracking结果
  auto qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
  detected_objects_sub_ = this->create_subscription<autoware_tracker::msg::DetectedObjectArray>(
      "/autoware_tracker/tracker/objects", qos,
      std::bind(&NaiveMotionPredict::objectsCallback, this, std::placeholders::_1));
  
  // 发布预测结果
  predicted_objects_pub_ = this->create_publisher<autoware_tracker::msg::DetectedObjectArray>(
      "/prediction/ObjectsPredictor", 1);
  predicted_paths_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/prediction/motion_predictor/path_markers", 1);

  // 新增 hric_msgs 发布
  hric_predicted_objects_pub_ = this->create_publisher<hric_msgs::msg::ObjectArray>(
      "/hric/prediction/objects", 1);
}

NaiveMotionPredict::~NaiveMotionPredict() {}

void NaiveMotionPredict::initializeROSmarker(
    const std_msgs::msg::Header& header, const geometry_msgs::msg::Point& position,
    const int object_id, float object_width,
    visualization_msgs::msg::Marker& predicted_line) {
  predicted_line.lifetime = rclcpp::Duration::from_seconds(0.2);
  predicted_line.header.frame_id = header.frame_id;
  predicted_line.header.stamp = header.stamp;
  predicted_line.ns = "predicted_line";
  predicted_line.action = visualization_msgs::msg::Marker::ADD;
  predicted_line.pose.orientation.w = 1.0;
  predicted_line.id = object_id;
  predicted_line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  predicted_line.scale.x = object_width;

  // Points are green
  predicted_line.color.r = 1.0f;
  predicted_line.color.a = 0.5;

  geometry_msgs::msg::Point p;
  p.x = position.x;
  p.y = position.y;
  p.z = position.z;
  predicted_line.points.push_back(p);
}

void NaiveMotionPredict::makePrediction(
    const autoware_tracker::msg::DetectedObject& object,
    std::vector<autoware_tracker::msg::DetectedObject>& predicted_objects_vec,
    visualization_msgs::msg::Marker& predicted_line) {
  autoware_tracker::msg::DetectedObject target_object = object;
  //target_object.score = MAX_PREDICTION_SCORE_;

  initializeROSmarker(object.header, object.pose.position, object.id,
                      object.dimensions.y, predicted_line);
  for (int ith_prediction = 0; ith_prediction < num_prediction_; ith_prediction++) 
  {
    autoware_tracker::msg::DetectedObject predicted_object =
        generatePredictedObject(target_object);
    // predicted_object.score = (-1 / (interval_sec_ * num_prediction_)) *
    //                              ith_prediction * interval_sec_ +
    //                          MAX_PREDICTION_SCORE_;
    predicted_objects_vec.push_back(predicted_object);
    target_object = predicted_object;

    geometry_msgs::msg::Point p;
    p.x = predicted_object.pose.position.x;
    p.y = predicted_object.pose.position.y;
    p.z = predicted_object.pose.position.z;
    predicted_line.points.push_back(p);
  }
}

/*
This package is a template package for more sopisticated prediction packages.
Feel free to change/modify generatePredictedObject function
and send pull request to custom
 */

autoware_tracker::msg::DetectedObject NaiveMotionPredict::generatePredictedObject(
    const autoware_tracker::msg::DetectedObject& object) {
  autoware_tracker::msg::DetectedObject predicted_object;

  double velocity = object.velocity.linear.x;
  double yaw = generateYawFromQuaternion(object.pose.orientation);
  double yawd = object.acceleration.linear.y;

  if (object.behavior_state == MotionModel::CV) {
    // std::cout<<"CV"<<std::endl;
    // std::cout<<"velocity is " << velocity <<std::endl;
    // std::cout<<"yaw is " << yaw <<std::endl;
    // std::cout<<"yawd is " << yawd <<std::endl;

    predicted_object = moveConstantVelocity(object);
  } else if (object.behavior_state == MotionModel::CTRV) {
    // std::cout<<"CTRV"<<std::endl;
    // std::cout<<"velocity is " << velocity <<std::endl;
    // std::cout<<"yaw is " << yaw <<std::endl;
    // std::cout<<"yawd is " << yawd <<std::endl;
    predicted_object = moveConstantVelocity(object);
    // predicted_object = moveConstantTurnRateVelocity(object);
  } else {
    // std::cout<<"RM"<<std::endl;
    // std::cout<<"velocity is " << velocity <<std::endl;
    // std::cout<<"yaw is " << yaw <<std::endl;
    // std::cout<<"yawd is " << yawd <<std::endl;
    // This is because random motion's velocity is 0
    predicted_object = object;
  }

  return predicted_object;
}

geometry_msgs::msg::PolygonStamped NaiveMotionPredict::getPredictedConvexHull(
    const geometry_msgs::msg::PolygonStamped& in_polygon, const double delta_x,
    const double delta_y) {
  geometry_msgs::msg::PolygonStamped out_polygon;
  out_polygon.header = in_polygon.header;
  for (auto point : in_polygon.polygon.points) {
    geometry_msgs::msg::Point32 out_point;
    out_point.x = point.x + delta_x;
    out_point.y = point.y + delta_y;
    out_point.z = point.z;
    out_polygon.polygon.points.push_back(out_point);
  }
  return out_polygon;
}

autoware_tracker::msg::DetectedObject NaiveMotionPredict::moveConstantVelocity(
    const autoware_tracker::msg::DetectedObject& object) {
  autoware_tracker::msg::DetectedObject predicted_object;
  predicted_object = object;
  double px = object.pose.position.x;
  double py = object.pose.position.y;
  double velocity = object.velocity.linear.x;
  double yaw = generateYawFromQuaternion(object.pose.orientation);

  double delta_x = velocity * cos(yaw) * interval_sec_;
  double delta_y = velocity * sin(yaw) * interval_sec_;

  // predicted state values
  double prediction_px = px + delta_x;
  double prediction_py = py + delta_y;

  predicted_object.pose.position.x = prediction_px;
  predicted_object.pose.position.y = prediction_py;

  predicted_object.convex_hull =
      getPredictedConvexHull(object.convex_hull, delta_x, delta_y);

  return predicted_object;
}

autoware_tracker::msg::DetectedObject NaiveMotionPredict::moveConstantTurnRateVelocity(
    const autoware_tracker::msg::DetectedObject& object) {
  autoware_tracker::msg::DetectedObject predicted_object;
  predicted_object = object;
  double px = object.pose.position.x;
  double py = object.pose.position.y;
  double velocity = object.velocity.linear.x;
  double yaw = generateYawFromQuaternion(object.pose.orientation);
  double yawd = object.acceleration.linear.y;

  // predicted state values
  double prediction_px, prediction_py, delta_x, delta_y;

  // avoid division by zero
  if (fabs(yawd) > 0.001) {
    delta_x = velocity / yawd * (sin(yaw + yawd * interval_sec_) - sin(yaw));
    delta_y = velocity / yawd * (cos(yaw) - cos(yaw + yawd * interval_sec_));
    prediction_px = px + delta_x;
    prediction_py = py + delta_y;
  } else {
    delta_x = velocity * interval_sec_ * cos(yaw);
    delta_y = velocity * interval_sec_ * sin(yaw);
    prediction_px = px + delta_x;
    prediction_py = py + delta_y;
  }
  double prediction_yaw = yaw + yawd * interval_sec_;

  while (prediction_yaw > M_PI) prediction_yaw -= 2. * M_PI;
  while (prediction_yaw < -M_PI) prediction_yaw += 2. * M_PI;

  predicted_object.pose.position.x = prediction_px;
  predicted_object.pose.position.y = prediction_py;
  tf2::Quaternion q;
  q.setRPY(0, 0, prediction_yaw);
  predicted_object.pose.orientation.x = q.x();
  predicted_object.pose.orientation.y = q.y();
  predicted_object.pose.orientation.z = q.z();
  predicted_object.pose.orientation.w = q.w();

  predicted_object.convex_hull =
      getPredictedConvexHull(object.convex_hull, delta_x, delta_y);

  return predicted_object;
}

double NaiveMotionPredict::generateYawFromQuaternion(
    const geometry_msgs::msg::Quaternion& quaternion) {
  tf2::Quaternion q(quaternion.x, quaternion.y, quaternion.z, quaternion.w);
  tf2::Matrix3x3 m(q);
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);
  return yaw;
}

void NaiveMotionPredict::objectsCallback(
    const autoware_tracker::msg::DetectedObjectArray::SharedPtr input) {
  predict_start = std::chrono::system_clock::now();

  //ADINFO("1 ");
  
  // 1.init output
  autoware_tracker::msg::DetectedObjectArray output;
  visualization_msgs::msg::MarkerArray predicted_lines;
  output = *input;

  // if(output.objects.size()){
  //   ClearAllMarker();
  // }

  // 2.if objectnis valid ,calculate the predicted line and update the output
  // then pub
  for (auto& object : output.objects) {

    visualization_msgs::msg::Marker predicted_line;
    if ((object.pose_reliable) && (isObjectValid(object))) {
      std::vector<autoware_tracker::msg::DetectedObject> predicted_objects_vec;
      makePrediction(object, predicted_objects_vec, predicted_line);
      predicted_line.header.frame_id = "base_link";
      predicted_line.header.stamp = input->header.stamp;

      unsigned int predict_trj_points_number = predicted_objects_vec.size();
      std::vector<double> predict_trj_s;
      double trj_s = 0;
      predict_trj_s.push_back(trj_s);
      for (unsigned int i = 1; i < predict_trj_points_number; i++) {
        double s = sqrt((predicted_objects_vec[i].pose.position.x -
                         predicted_objects_vec[i - 1].pose.position.x) *
                            (predicted_objects_vec[i].pose.position.x -
                             predicted_objects_vec[i - 1].pose.position.x) +
                        (predicted_objects_vec[i].pose.position.y -
                         predicted_objects_vec[i - 1].pose.position.y) *
                            (predicted_objects_vec[i].pose.position.y -
                             predicted_objects_vec[i - 1].pose.position.y));
        trj_s += s;
        predict_trj_s.push_back(trj_s);
      }
      //ADINFO("2 ");
      int first_number = 0;
      for (auto& predicted_object : predicted_objects_vec) {
        autoware_tracker::msg::TrajectoryPoint point_tmp;
        point_tmp.relative_time = (first_number + 1) * interval_sec_;
        point_tmp.x = predicted_object.pose.position.x;
        point_tmp.y = predicted_object.pose.position.y;
        point_tmp.yaw =
            generateYawFromQuaternion(predicted_object.pose.orientation);
        point_tmp.s = predict_trj_s[first_number];
        first_number++;
        point_tmp.v = predicted_object.velocity.linear.x;
        point_tmp.a = predicted_object.acceleration.linear.x;

        object.prediction_traj_points.push_back(point_tmp);
      }
      predicted_lines.markers.push_back(predicted_line);
    } else {
      for (int i = 0; i < num_prediction_; i++) {
        autoware_tracker::msg::TrajectoryPoint point_tmp;
        point_tmp.relative_time = (i + 1) * interval_sec_;
        point_tmp.x = object.pose.position.x;
        point_tmp.y = object.pose.position.y;
        point_tmp.yaw = generateYawFromQuaternion(object.pose.orientation);
        point_tmp.s = 0;
        point_tmp.v = 0;
        point_tmp.a = 0;

        object.prediction_traj_points.push_back(point_tmp);
      }
    }
  }
  //ADINFO("3 ");

  output.header.frame_id = output.header.frame_id;
  output.header.stamp = this->now();

  predicted_objects_pub_->publish(output);

  // 发布转换并发布 hric_msgs 消息
  hric_msgs::msg::ObjectArray hric_output;
  convertToHricMessage(output, hric_output);
  std::cout << "hric_output.objects.size() = " << hric_output.objects.size()
            << std::endl;
  hric_predicted_objects_pub_->publish(hric_output);

  predicted_paths_pub_->publish(predicted_lines);
  //ADINFO("4 ");
  predict_end = std::chrono::system_clock::now();
  // std::cout<< "predict dt  = " << std::chrono::duration_cast<std::chrono::microseconds>(predict_end - predict_start).count() / 1000.0<<std::endl;
}

bool NaiveMotionPredict::isObjectValid(
    const autoware_tracker::msg::DetectedObject& in_object) {
  double distance = std::sqrt(std::pow(in_object.pose.position.x, 2) +
                              std::pow(in_object.pose.position.y, 2));
  if (  ! in_object.valid ||
      std::isnan(in_object.pose.orientation.x) ||
      std::isnan(in_object.pose.orientation.y) ||
      std::isnan(in_object.pose.orientation.z) ||
      std::isnan(in_object.pose.orientation.w) ||
      std::isnan(in_object.pose.position.x) ||
      std::isnan(in_object.pose.position.y) ||
      std::isnan(in_object.pose.position.z) ||
      (distance <= filter_out_close_object_threshold_) ||
      (in_object.dimensions.x <= 0.1) || (in_object.dimensions.y <= 0.1) ||
      (in_object.dimensions.z <= -0.1) || (in_object.dimensions.x >= 5) ||
      (in_object.dimensions.y >= 5) || (in_object.dimensions.z >= 4))
  {
    return false;
  }
  return true;
}  // end IsObjectValid

void NaiveMotionPredict::ClearAllMarker() {
  visualization_msgs::msg::MarkerArray clear_marker_array;
  visualization_msgs::msg::Marker dummy_marker;
  dummy_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  clear_marker_array.markers.push_back(dummy_marker);
  predicted_paths_pub_->publish(clear_marker_array);
}

void NaiveMotionPredict::convertToHricMessage(
    const autoware_tracker::msg::DetectedObjectArray& input,
    hric_msgs::msg::ObjectArray& output)
{
  output.header = input.header;
  output.objects.clear();
  
  for (const auto& det_obj : input.objects)
  {
    hric_msgs::msg::Object hric_obj;
    
    // 基本字段转换
    hric_obj.id = det_obj.id;
    // hric_obj.header = det_obj.header;
    
    // 位置信息
    hric_obj.position.x = det_obj.pose.position.x;
    hric_obj.position.y = det_obj.pose.position.y;
    hric_obj.position.z = det_obj.pose.position.z;
    
    // 姿态信息
    hric_obj.orientation = det_obj.pose.orientation;
    
    // 速度信息
    hric_obj.velocity = det_obj.velocity;
    
    // 尺寸信息
    hric_obj.dimension.x = det_obj.dimensions.x;
    hric_obj.dimension.y = det_obj.dimensions.y;
    hric_obj.dimension.z = det_obj.dimensions.z;
    
    // 多边形信息 (convex_hull -> shape)
    // hric_obj.shape.header = det_obj.convex_hull.header;
    for (const auto& point : det_obj.convex_hull.polygon.points)
    {
      geometry_msgs::msg::Point32 hric_point;
      hric_point.x = point.x;
      hric_point.y = point.y;
      hric_point.z = point.z;
      hric_obj.shape.points.push_back(hric_point);
    }

    // traject
    for(const auto& traj_point : det_obj.prediction_traj_points)
    {
      hric_msgs::msg::TrajectoryPoint hric_traj_point;
      hric_traj_point.pose.position.x = traj_point.x;
      hric_traj_point.pose.position.y = traj_point.y;
      hric_traj_point.pose.position.z = 0;

      tf2::Quaternion q;
      q.setRPY(0, 0, traj_point.yaw);
      hric_traj_point.pose.orientation.x = q.x();
      hric_traj_point.pose.orientation.y = q.y();
      hric_traj_point.pose.orientation.z = q.z();
      hric_traj_point.pose.orientation.w = q.w();

      hric_traj_point.velocity.linear.x = traj_point.v;

      hric_traj_point.accumulated_s = traj_point.s;
      hric_traj_point.t = traj_point.relative_time;
      hric_traj_point.a = traj_point.a;
      hric_traj_point.kappa = traj_point.kappa;

      hric_obj.trajectory_points.push_back(hric_traj_point);

    }
    
    // 类型转换 (根据实际 label 映射)
    hric_obj.type = 0;  // 默认类型，可根据 det_obj.label 进行映射
    if (!det_obj.label.empty())
    {
      // 示例：根据 label 字符串转换为 type 枚举
      if (det_obj.label == "car" || det_obj.label == "1")
        hric_obj.type = 1;
      else if (det_obj.label == "pedestrian" || det_obj.label == "2")
        hric_obj.type = 2;
      else if (det_obj.label == "bicycle" || det_obj.label == "3")
        hric_obj.type = 3;
    }
    
    // 置信度
    // hric_obj.score = 1.0;  // 或从 det_obj.score 获取
    
    output.objects.push_back(hric_obj);
  }
}