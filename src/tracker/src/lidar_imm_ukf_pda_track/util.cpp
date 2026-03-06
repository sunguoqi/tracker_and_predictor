#include "util.h"

/**
 * @brief 计算多边形的凸包（使用 Andrew 单调链算法）
 * @param polygon 输入的多边形
 * @return 凸包多边形
 */
geometry_msgs::msg::Polygon calculateConvexHull(const geometry_msgs::msg::Polygon& polygon)
{
  geometry_msgs::msg::Polygon convex_hull;
  
  size_t point_count = polygon.points.size();
  
  // 边界情况：点数少于 3 个，直接返回原多边形
  if (point_count < 3)
  {
    // RCLCPP_WARN(this->get_logger(), "Polygon has less than 3 points, return original!");
    std::cout << "Polygon has less than 3 points, return original!" << std::endl;
    convex_hull.points = polygon.points;
    return convex_hull;
  }
  
  // 1. 按 x 坐标排序（x 相同则按 y 排序）
  std::vector<geometry_msgs::msg::Point32> points = polygon.points;
  std::sort(points.begin(), points.end(), 
    [](const geometry_msgs::msg::Point32& a, const geometry_msgs::msg::Point32& b) {
      if (a.x != b.x) return a.x < b.x;
      return a.y < b.y;
    });
  
  // 2. 构建下凸包
  std::vector<geometry_msgs::msg::Point32> lower_hull;
  for (const auto& point : points)
  {
    while (lower_hull.size() >= 2)
    {
      // 计算叉积判断转向
      double cross = crossProduct(lower_hull[lower_hull.size() - 2], 
                                   lower_hull.back(), point);
      if (cross <= 0)  // 非逆时针，移除最后一个点
      {
        lower_hull.pop_back();
      }
      else
      {
        break;
      }
    }
    lower_hull.push_back(point);
  }
  
  // 3. 构建上凸包
  std::vector<geometry_msgs::msg::Point32> upper_hull;
  for (auto it = points.rbegin(); it != points.rend(); ++it)
  {
    while (upper_hull.size() >= 2)
    {
      double cross = crossProduct(upper_hull[upper_hull.size() - 2], 
                                   upper_hull.back(), *it);
      if (cross <= 0)
      {
        upper_hull.pop_back();
      }
      else
      {
        break;
      }
    }
    upper_hull.push_back(*it);
  }
  
  // 4. 合并上下凸包（移除重复的首尾点）
  lower_hull.pop_back();  // 移除最后一个点（与上凸包起点重复）
  upper_hull.pop_back();  // 移除最后一个点（与下凸包起点重复）
  
  convex_hull.points = lower_hull;
  convex_hull.points.insert(convex_hull.points.end(), 
                            upper_hull.begin(), upper_hull.end());
  
  // 5. 保持 z 坐标一致性（取平均值）
  if (!convex_hull.points.empty())
  {
    double avg_z = 0;
    for (const auto& point : convex_hull.points)
    {
      avg_z += point.z;
    }
    avg_z /= convex_hull.points.size();
    
    for (auto& point : convex_hull.points)
    {
      point.z = avg_z;
    }
  }

  std::cout << "Convex hull computed with " << convex_hull.points.size() << " points" << std::endl;
  
  return convex_hull;
}

/**
 * @brief 计算三点叉积（用于判断转向）
 * @param p1 点 1
 * @param p2 点 2
 * @param p3 点 3
 * @return 叉积值 (>0 逆时针，<0 顺时针，=0 共线)
 */
double crossProduct(const geometry_msgs::msg::Point32& p1,
                    const geometry_msgs::msg::Point32& p2,
                    const geometry_msgs::msg::Point32& p3)
{
  return (p2.x - p1.x) * (p3.y - p1.y) - (p2.y - p1.y) * (p3.x - p1.x);
}