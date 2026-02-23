#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

class Pc2ToLivox2 : public rclcpp::Node
{
public:
  Pc2ToLivox2() : Node("pc2_to_livox2")
  {
    in_topic_  = declare_parameter<std::string>("in_topic",  "/points");
    out_topic_ = declare_parameter<std::string>("out_topic", "/livox/lidar");
    out_frame_ = declare_parameter<std::string>("out_frame", "");
    scan_rate_ = declare_parameter<double>("scan_rate", 10.0);

    // EXPERIMENTO: si true, todos los puntos llevan offset_time=0
    constant_offset_time_ = declare_parameter<bool>("constant_offset_time", true);

    intensity_field_ = declare_parameter<std::string>("intensity_field", "intensity");
    intensity_scale_ = declare_parameter<double>("intensity_scale", 1.0);
    clamp_0_255_ = declare_parameter<bool>("clamp_intensity_0_255", true);

    line_mode_ = declare_parameter<std::string>("line_mode", "zero"); // zero|mod
    num_lines_ = declare_parameter<int>("num_lines", 6);

    pub_ = create_publisher<livox_ros_driver2::msg::CustomMsg>(out_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());

    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      in_topic_, rclcpp::SensorDataQoS(),
      std::bind(&Pc2ToLivox2::cb, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
                "pc2_to_livox2: %s (PointCloud2) -> %s (CustomMsg). constant_offset_time=%s scan_rate=%.2f",
                in_topic_.c_str(), out_topic_.c_str(),
                constant_offset_time_ ? "true" : "false",
                scan_rate_);
  }

private:
  static bool has_field(const sensor_msgs::msg::PointCloud2 &msg, const std::string &name)
  {
    for (const auto &f : msg.fields) if (f.name == name) return true;
    return false;
  }

  uint8_t compute_line(size_t i) const
  {
    if (line_mode_ == "mod" && num_lines_ > 0)
      return static_cast<uint8_t>(i % static_cast<size_t>(num_lines_));
    return 0;
  }

  uint8_t to_reflectivity(float v) const
  {
    double x = static_cast<double>(v) * intensity_scale_;
    if (clamp_0_255_) {
      if (x < 0.0) x = 0.0;
      if (x > 255.0) x = 255.0;
    }
    return static_cast<uint8_t>(x);
  }

  void cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    const size_t N = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
    if (N == 0) return;

    const bool has_intensity = has_field(*msg, intensity_field_);

    livox_ros_driver2::msg::CustomMsg out;
    out.header = msg->header;
    if (!out_frame_.empty()) out.header.frame_id = out_frame_;

    // timebase en ns (timestamp del header)
    out.timebase = static_cast<uint64_t>(msg->header.stamp.sec) * 1000000000ULL +
                   static_cast<uint64_t>(msg->header.stamp.nanosec);
    out.point_num = static_cast<uint32_t>(N);
    out.lidar_id = 0;
    out.points.resize(N);

    // offset_time en ns dentro del scan (si constant_offset_time=false)
    const double scan_period = 1.0 / std::max(0.1, scan_rate_);
    const double dt_ns = (scan_period * 1e9) / static_cast<double>(N);

    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");

    if (has_intensity) {
      sensor_msgs::PointCloud2ConstIterator<float> it_i(*msg, intensity_field_);
      for (size_t i = 0; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++it_i, ++i) {
        auto &p = out.points[i];
        p.offset_time  = constant_offset_time_ ? 0u : static_cast<uint32_t>(i * dt_ns);
        p.x = *it_x; p.y = *it_y; p.z = *it_z;
        p.reflectivity = to_reflectivity(*it_i);
        p.tag = 0;
        p.line = compute_line(i);
      }
    } else {
      for (size_t i = 0; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++i) {
        auto &p = out.points[i];
        p.offset_time  = constant_offset_time_ ? 0u : static_cast<uint32_t>(i * dt_ns);
        p.x = *it_x; p.y = *it_y; p.z = *it_z;
        p.reflectivity = 0;
        p.tag = 0;
        p.line = compute_line(i);
      }
    }

    pub_->publish(out);
  }

  std::string in_topic_, out_topic_, out_frame_;
  std::string intensity_field_, line_mode_;
  double scan_rate_, intensity_scale_;
  bool clamp_0_255_;
  bool constant_offset_time_;
  int num_lines_;

  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Pc2ToLivox2>());
  rclcpp::shutdown();
  return 0;
}
