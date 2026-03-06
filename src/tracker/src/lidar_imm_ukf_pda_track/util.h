#ifndef UTIL_H
#define UTIL_H

#include <iostream>
#include <geometry_msgs/msg/polygon.hpp>
#include <algorithm>

// 添加函数声明
geometry_msgs::msg::Polygon calculateConvexHull(
    const geometry_msgs::msg::Polygon& polygon);


// 添加辅助函数声明
double crossProduct(const geometry_msgs::msg::Point32& p1,
                    const geometry_msgs::msg::Point32& p2,
                    const geometry_msgs::msg::Point32& p3);


#endif