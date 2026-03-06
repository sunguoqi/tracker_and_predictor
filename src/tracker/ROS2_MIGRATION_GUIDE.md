# ROS1到ROS2转换指南

本文档说明autoware_tracker包从ROS1迁移到ROS2所需的主要代码更改。

## 已完成的更改

### 1. package.xml
- 更新为format="3"
- 将catkin改为ament_cmake
- 将roscpp改为rclcpp
- 将tf改为tf2和tf2_ros
- 更新消息生成依赖

### 2. CMakeLists.txt
- 使用ament_cmake替代catkin
- 使用rosidl_generate_interfaces生成消息
- 更新可执行文件的依赖声明
- 添加install规则

### 3. Launch文件
- 创建run.launch.py (Python格式)替代run.launch (XML格式)
- 使用rviz2替代rviz

### 4. 消息文件
- 更新消息引用格式（DetectedObject -> autoware_tracker/DetectedObject）

### 5. 头文件
- visualize_detected_objects.h: 更新为继承rclcpp::Node
- imm_ukf_pda.h: 更新为继承rclcpp::Node
- 更新所有ROS消息类型引用

### 6. Main函数
- visualize_detected_objects_main.cpp: 已更新
- imm_ukf_pda_main.cpp: 已更新

## 需要手动完成的C++实现文件更改

由于实现文件较大，以下是需要在.cpp文件中进行的主要API更改：

### visualize_detected_objects.cpp

**构造函数更改：**
```cpp
// ROS1
VisualizeDetectedObjects::VisualizeDetectedObjects() : arrow_height_(0.5), label_height_(1.0)
{
  ros::NodeHandle private_nh_;
  private_nh_.param<double>("object_speed_threshold", object_speed_threshold_, 0.1);
  ROS_INFO("[%s] object_speed_threshold: %.2f", __APP_NAME__, object_speed_threshold_);

  subscriber_detected_objects_ = node_handle_.subscribe(...);
  publisher_markers_ = node_handle_.advertise<...>(...);
}

// ROS2
VisualizeDetectedObjects::VisualizeDetectedObjects()
  : Node("visualize_detected_objects"), arrow_height_(0.5), label_height_(1.0)
{
  this->declare_parameter("object_speed_threshold", 0.1);
  object_speed_threshold_ = this->get_parameter("object_speed_threshold").as_double();
  RCLCPP_INFO(this->get_logger(), "[%s] object_speed_threshold: %.2f", __APP_NAME__, object_speed_threshold_);

  subscriber_detected_objects_ = this->create_subscription<...>(...);
  publisher_markers_ = this->create_publisher<...>(...);
}
```

**回调函数更改：**
```cpp
// ROS1
void DetectedObjectsCallback(const autoware_tracker::DetectedObjectArray &in_objects)

// ROS2
void DetectedObjectsCallback(const autoware_tracker::msg::DetectedObjectArray::SharedPtr in_objects)
```

**日志宏更改：**
- ROS_INFO -> RCLCPP_INFO(this->get_logger(), ...)
- ROS_WARN -> RCLCPP_WARN(this->get_logger(), ...)
- ROS_ERROR -> RCLCPP_ERROR(this->get_logger(), ...)

**消息类型更改：**
- std_msgs::ColorRGBA -> std_msgs::msg::ColorRGBA
- visualization_msgs::Marker -> visualization_msgs::msg::Marker
- visualization_msgs::MarkerArray -> visualization_msgs::msg::MarkerArray

### imm_ukf_pda.cpp

**构造函数更改：**
```cpp
// ROS1
ImmUkfPda::ImmUkfPda() : private_nh_("~"), tf_listener_(ros::Duration(10))
{
  private_nh_.param<std::string>("input_topic", input_topic_, "/detection/lidar_detector/objects");

  sub_detected_array_ = node_handle_.subscribe(input_topic_, 1, &ImmUkfPda::callback, this);
  pub_object_array_ = node_handle_.advertise<...>(...);
}

// ROS2
ImmUkfPda::ImmUkfPda() : Node("imm_ukf_pda_tracker")
{
  this->declare_parameter("input_topic", "/detection/lidar_detector/objects");
  input_topic_ = this->get_parameter("input_topic").as_string();

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  sub_detected_array_ = this->create_subscription<...>(...);
  pub_object_array_ = this->create_publisher<...>(...);
}
```

**TF查询更改：**
```cpp
// ROS1
tf_listener_.lookupTransform(target_frame, source_frame, ros::Time(0), transform);

// ROS2
transform = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);
```

**时间戳更改：**
```cpp
// ROS1
ros::Time::now()
msg.header.stamp = ros::Time::now();

// ROS2
this->now()
msg.header.stamp = this->now();
```

**参数获取更改：**
```cpp
// ROS1
private_nh_.param<double>("gating_threshold", gating_thres_, 9.22);

// ROS2
this->declare_parameter("gating_threshold", 9.22);
gating_thres_ = this->get_parameter("gating_threshold").as_double();
```

**发布消息更改：**
```cpp
// ROS1
pub_object_array_.publish(msg);

// ROS2
pub_object_array_->publish(msg);
```

## 编译和测试

完成上述更改后：

```bash
cd /home/nvidia/project
colcon build --packages-select autoware_tracker
source install/setup.bash
ros2 launch autoware_tracker run.launch.py
```

## 注意事项

1. 所有的ros::包引用需要改为rclcpp::
2. 所有的消息类型需要添加::msg::命名空间
3. TF库从tf改为tf2
4. 参数服务器API完全不同
5. 回调函数签名改为使用SharedPtr
6. 发布者和订阅者使用智能指针
