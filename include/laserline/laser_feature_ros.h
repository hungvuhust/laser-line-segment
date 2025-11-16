/*
mobile robot pose from laser
*/

#ifndef _LASER_FEATURE_ROS_H_
#define _LASER_FEATURE_ROS_H_

#include <vector>
#include <iostream>
#include <stdio.h>
#include <math.h>
#include <memory>
#include <string>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "laserline/line_feature.h"
#include "laserline/fstruct.h"

namespace line_feature {

class LaserFeatureROS : public rclcpp::Node {
public:
  explicit LaserFeatureROS(
    const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  //
  ~LaserFeatureROS();
  //
  void startgame();

private:
  // member function
  // Xuất bản thông điệp phân đoạn đường thẳng dưới dạng Marker (không dùng nữa)
  void publishMarkerMsg(const std::vector<gline> &,
                        visualization_msgs::msg::Marker &marker_msg);

  // Tạo và xuất bản PointCloud2 từ các đoạn thẳng
  void publishPointCloud2(const std::vector<gline> &,
                          const sensor_msgs::msg::LaserScan::SharedPtr &);
  // Hàm bắt đầu, bao gồm đọc tệp (thông tin bản đồ tiên nghiệm, v.v.)
  //  load params
  void load_params();
  // Tham số góc
  void compute_bearing(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  // Hàm thread laser (hàm callback node ROS), thu thập laser và xử lý, tần số
  // xử lý dựa theo tần số thu thập
  void scanValues(const sensor_msgs::msg::LaserScan::SharedPtr msg);

private:
  // Thông tin tham số laser
  bool        com_bearing_flag;
  bool        show_lines_;
  double      m_startAng;
  double      m_AngInc;
  LineFeature line_feature_;

  std::string frame_id_;
  std::string scan_topic_;

  std::vector<gline>                                           m_gline;
  std::vector<line>                                            m_line;
  // ROS2
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscriber_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
    marker_publisher_;  // Không dùng nữa
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
    pointcloud_publisher_;
};

}  // namespace line_feature
#endif  // _LASER_FEATURE_ROS_H_
