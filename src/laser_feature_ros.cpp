#include "laserline/laser_feature_ros.h"
#include "sys/time.h"

namespace line_feature {

LaserFeatureROS::LaserFeatureROS(const rclcpp::NodeOptions& options)
  : Node("laserline", options), com_bearing_flag(false) {
  load_params();

  scan_subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_,
    10,
    std::bind(&LaserFeatureROS::scanValues, this, std::placeholders::_1));

  if (show_lines_) {
    // Giữ lại publisher cũ để tương thích với code cũ
    marker_publisher_ = this->create_publisher<visualization_msgs::msg::Marker>(
      "publish_line_markers", 10);

    // Thêm publisher mới cho PointCloud2
    pointcloud_publisher_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "filled_laser_lines", 10);
  }
}

LaserFeatureROS::~LaserFeatureROS() {
}

void LaserFeatureROS::compute_bearing(
  const sensor_msgs::msg::LaserScan::SharedPtr scan_msg) {
  double angle_increment_, angle_start_;
  angle_increment_ = scan_msg->angle_increment;
  angle_start_     = scan_msg->angle_min;

  line_feature_.set_angle_increment(angle_increment_);
  line_feature_.set_angle_start(angle_start_);

  std::vector<double>       bearings, cos_bearings, sin_bearings;
  std::vector<unsigned int> index;
  unsigned int              i = 0;
  for (double b = scan_msg->angle_min; b <= scan_msg->angle_max;
       b += scan_msg->angle_increment) {
    bearings.push_back(b);
    cos_bearings.push_back(cos(b));
    sin_bearings.push_back(sin(b));
    index.push_back(i);
    i++;
  }

  line_feature_.setCosSinData(bearings, cos_bearings, sin_bearings, index);
  RCLCPP_INFO(this->get_logger(), "Data has been cached.");
}

void LaserFeatureROS::scanValues(
  const sensor_msgs::msg::LaserScan::SharedPtr scan_msg) {
  if (!com_bearing_flag) {
    compute_bearing(scan_msg);
    com_bearing_flag = true;
  }

  std::vector<double> scan_ranges_doubles(scan_msg->ranges.begin(),
                                          scan_msg->ranges.end());
  line_feature_.setRangeData(scan_ranges_doubles);

  startgame();
}

void LaserFeatureROS::publishMarkerMsg(
  const std::vector<gline>&        m_gline,
  visualization_msgs::msg::Marker& marker_msg) {
  marker_msg.ns      = "line_extraction";
  marker_msg.id      = 0;
  marker_msg.type    = visualization_msgs::msg::Marker::LINE_LIST;
  marker_msg.scale.x = 0.1;
  marker_msg.color.r = 1.0;
  marker_msg.color.g = 0.0;
  marker_msg.color.b = 0.0;
  marker_msg.color.a = 1.0;

  for (std::vector<gline>::const_iterator cit = m_gline.begin();
       cit != m_gline.end();
       ++cit) {
    geometry_msgs::msg::Point p_start;
    p_start.x = cit->x1;
    p_start.y = cit->y1;
    p_start.z = 0;
    marker_msg.points.push_back(p_start);
    geometry_msgs::msg::Point p_end;
    p_end.x = cit->x2;
    p_end.y = cit->y2;
    p_end.z = 0;
    marker_msg.points.push_back(p_end);
  }
  marker_msg.header.frame_id = "laser";
  marker_msg.header.stamp    = this->now();
}

// Hàm chính
void LaserFeatureROS::publishPointCloud2(
  const std::vector<gline>&                     glines,
  const sensor_msgs::msg::LaserScan::SharedPtr& scan_msg) {
  // Tạo point cloud mới
  sensor_msgs::msg::PointCloud2 cloud;

  // Đối với mỗi đoạn thẳng, tạo các điểm nằm trên đoạn thẳng đó
  for (const auto& line : glines) {
    // Tính toán vector chỉ hướng của đoạn thẳng
    double dx     = line.x2 - line.x1;
    double dy     = line.y2 - line.y1;
    double length = std::sqrt(dx * dx + dy * dy);

    // Chuẩn hóa vector chỉ hướng
    dx /= length;
    dy /= length;

    // Tạo các điểm dọc theo đoạn thẳng với mật độ cao
    const double density    = 0.01;  // 1cm giữa các điểm
    int          num_points = static_cast<int>(length / density) + 1;

    for (int i = 0; i < num_points; ++i) {
      double t = static_cast<double>(i) /
                 (num_points - 1);  // Tham số đường thẳng [0, 1]
      double x = line.x1 + t * (line.x2 - line.x1);
      double y = line.y1 + t * (line.y2 - line.y1);

      geometry_msgs::msg::Point point;
      point.x = x;
      point.y = y;
      point.z = 0.0;

      cloud.data.push_back(point.x);
      cloud.data.push_back(point.y);
      cloud.data.push_back(point.z);
    }
  }
  cloud.header.stamp    = scan_msg->header.stamp;
  cloud.header.frame_id = frame_id_;
  pointcloud_publisher_->publish(cloud);
}

void LaserFeatureROS::startgame() {
  std::vector<line>  lines;
  std::vector<gline> glines;
  line_feature_.extractLines(lines, glines);

  // Also publish markers if parameter publish_markers is set to true
  if (show_lines_) {
    // Xuất bản marker (giữ lại để tương thích ngược)
    visualization_msgs::msg::Marker marker_msg;
    publishMarkerMsg(glines, marker_msg);
    marker_publisher_->publish(marker_msg);

    // Xuất bản PointCloud2 với các đoạn thẳng đã được làm đầy
    // Lưu ý: Chúng ta cần thông điệp scan gốc để lấy timestamp và frame_id
    auto scan_msg             = std::make_shared<sensor_msgs::msg::LaserScan>();
    scan_msg->header.stamp    = this->now();
    scan_msg->header.frame_id = frame_id_;
    publishPointCloud2(glines, scan_msg);
  }
}

// Load ROS parameters
void LaserFeatureROS::load_params() {
  RCLCPP_INFO(this->get_logger(), "*************************************");
  RCLCPP_INFO(this->get_logger(), "PARAMETERS:");

  // Get parameters with ROS 2 parameter API
  this->declare_parameter("frame_id", "laser");
  this->declare_parameter("scan_topic", "scan");
  this->declare_parameter("show_lines", true);
  this->declare_parameter("least_thresh", 0.04);
  this->declare_parameter("min_line_length", 0.5);
  this->declare_parameter("predict_distance", 0.1);
  this->declare_parameter("seed_line_points", 6);
  this->declare_parameter("min_line_points", 12);

  frame_id_ = this->get_parameter("frame_id").as_string();
  RCLCPP_INFO(this->get_logger(), "frame_id: %s", frame_id_.c_str());

  scan_topic_ = this->get_parameter("scan_topic").as_string();
  RCLCPP_INFO(this->get_logger(), "scan_topic: %s", scan_topic_.c_str());

  show_lines_ = this->get_parameter("show_lines").as_bool();
  RCLCPP_INFO(this->get_logger(),
              "show_lines: %s",
              show_lines_ ? "true" : "false");

  // Parameters for line extraction
  double least_thresh = this->get_parameter("least_thresh").as_double();
  line_feature_.set_least_threshold(least_thresh);
  RCLCPP_INFO(this->get_logger(), "least_thresh: %lf", least_thresh);

  double min_line_length = this->get_parameter("min_line_length").as_double();
  line_feature_.set_min_line_length(min_line_length);
  RCLCPP_INFO(this->get_logger(), "min_line_length: %lf", min_line_length);

  double predict_distance = this->get_parameter("predict_distance").as_double();
  line_feature_.set_predict_distance(predict_distance);
  RCLCPP_INFO(this->get_logger(), "predict_distance: %lf", predict_distance);

  int seed_line_points = this->get_parameter("seed_line_points").as_int();
  line_feature_.set_seed_line_points(seed_line_points);
  RCLCPP_INFO(this->get_logger(), "seed_line_points: %d", seed_line_points);

  int min_line_points = this->get_parameter("min_line_points").as_int();
  line_feature_.set_min_line_points(min_line_points);
  RCLCPP_INFO(this->get_logger(), "min_line_points: %d", min_line_points);

  RCLCPP_INFO(this->get_logger(), "*************************************");
}

}  // namespace line_feature
