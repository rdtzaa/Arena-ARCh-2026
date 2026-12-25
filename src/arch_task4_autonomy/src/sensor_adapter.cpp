// Gives the simulated LiDAR and IMU the message formats of the real drivers.
//
// Gazebo takes a whole scan at one instant and has no time per point.
//   mid360: livox_ros_driver2/CustomMsg with offset_time 0 for every point
//   vlp16:  PointCloud2 with x y z intensity time ring; time is 1 us, not 0, because FAST-LIO
//           guesses the times from the yaw of the points when the last one is not positive
// Gazebo renders the scan as a cube map. Where two faces meet, at azimuth -45 and -135 degrees, it
// blends ranges of different objects into points that hang in the air. Those columns are dropped.
// Nothing is passed on until the rover has stood still for 1.5 s: FAST-LIO takes the direction of
// gravity from its first messages, and here the rover first drops a few centimetres when it spawns.
// The IMU message is passed on without its orientation, which FAST-LIO does not need and
// the rules do not let us take from a magnetometer.
#include <cmath>
#include <cstring>
#include <memory>
#include <string>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

using sensor_msgs::msg::Imu;
using sensor_msgs::msg::PointCloud2;
using livox_ros_driver2::msg::CustomMsg;

class SensorAdapter : public rclcpp::Node
{
public:
  SensorAdapter() : Node("sensor_adapter")
  {
    const auto lidar = declare_parameter<std::string>("lidar", "mid360");
    const auto cloud_out = declare_parameter<std::string>("cloud_out", "/livox/lidar");
    const auto imu_out = declare_parameter<std::string>("imu_out", "/livox/imu");
    const auto qos = rclcpp::QoS(20);
    if (lidar == "mid360") {
      livox_ = create_publisher<CustomMsg>(cloud_out, qos);
      cloud_sub_ = create_subscription<PointCloud2>("/sim/lidar/points", qos,
        [this](PointCloud2::ConstSharedPtr m) { if (settled()) publish_livox(*m); });
    } else if (lidar == "vlp16") {
      velodyne_ = create_publisher<PointCloud2>(cloud_out, qos);
      cloud_sub_ = create_subscription<PointCloud2>("/sim/lidar/points", qos,
        [this](PointCloud2::ConstSharedPtr m) { if (settled()) publish_velodyne(*m); });
    } else {
      throw std::runtime_error("unknown lidar: " + lidar);
    }
    imu_ = create_publisher<Imu>(imu_out, rclcpp::QoS(400));
    imu_sub_ = create_subscription<Imu>("/sim/imu", rclcpp::QoS(400),
      [this](Imu::UniquePtr m) {
        if (!settled()) {
          const auto & a = m->linear_acceleration;
          const auto & w = m->angular_velocity;
          const bool still = std::hypot(w.x, w.y, w.z) < 0.02 &&
            std::abs(std::hypot(a.x, a.y, a.z) - 9.81) < 0.2;
          still_ = still ? still_ + 1 : 0;
          return;
        }
        m->header.frame_id = "body";
        m->orientation = geometry_msgs::msg::Quaternion();
        m->orientation_covariance.fill(0.0);
        m->orientation_covariance[0] = -1.0;   // "no orientation", see sensor_msgs/Imu
        imu_->publish(std::move(m));
      });
  }

private:
  bool settled() const { return still_ >= 300; }   // samples at 200 Hz

  static bool on_seam(float x, float y)
  {
    constexpr double deg = M_PI / 180;
    const double a = std::atan2(y, x);
    return std::abs(a + 45 * deg) < 0.6 * deg || std::abs(a + 135 * deg) < 0.6 * deg;
  }

  template<class F>
  static void for_each_return(const PointCloud2 & in, F f)
  {
    sensor_msgs::PointCloud2ConstIterator<float> x(in, "x"), y(in, "y"), z(in, "z"), i(in, "intensity");
    sensor_msgs::PointCloud2ConstIterator<uint16_t> ring(in, "ring");
    for (; x != x.end(); ++x, ++y, ++z, ++i, ++ring) {
      if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z) && !on_seam(*x, *y)) {
        f(*x, *y, *z, *i, *ring);
      }
    }
  }

  void publish_livox(const PointCloud2 & in)
  {
    auto out = std::make_unique<CustomMsg>();
    out->header = in.header;
    out->header.frame_id = "lidar_link";
    out->timebase = rclcpp::Time(in.header.stamp).nanoseconds();
    out->points.reserve(in.width * in.height);
    for_each_return(in, [&](float x, float y, float z, float intensity, uint16_t ring) {
      livox_ros_driver2::msg::CustomPoint p;
      p.offset_time = 0;
      p.x = x;
      p.y = y;
      p.z = z;
      p.reflectivity = static_cast<uint8_t>(std::min(255.f, std::max(0.f, intensity)));
      p.tag = 0;
      p.line = ring % 4;                       // the Mid-360 has 4 laser lines
      out->points.push_back(p);
    });
    out->point_num = out->points.size();
    livox_->publish(std::move(out));
  }

  void publish_velodyne(const PointCloud2 & in)
  {
#pragma pack(push, 1)
    struct Point { float x, y, z, intensity, time; uint16_t ring; };
#pragma pack(pop)
    std::vector<Point> points;
    points.reserve(in.width * in.height);
    for_each_return(in, [&](float x, float y, float z, float intensity, uint16_t ring) {
      points.push_back({x, y, z, intensity, 1e-6f, ring});
    });
    auto out = std::make_unique<PointCloud2>();
    out->header = in.header;
    out->header.frame_id = "lidar_link";
    using F = sensor_msgs::msg::PointField;
    const std::pair<const char *, uint8_t> fields[] = {
      {"x", F::FLOAT32}, {"y", F::FLOAT32}, {"z", F::FLOAT32}, {"intensity", F::FLOAT32},
      {"time", F::FLOAT32}, {"ring", F::UINT16}};
    uint32_t offset = 0;
    for (const auto & [name, type] : fields) {
      F f;
      f.name = name;
      f.offset = offset;
      f.datatype = type;
      f.count = 1;
      out->fields.push_back(f);
      offset += type == F::UINT16 ? 2 : 4;
    }
    out->point_step = sizeof(Point);
    out->height = 1;
    out->width = points.size();
    out->row_step = out->width * out->point_step;
    out->is_dense = true;
    out->data.resize(out->row_step);
    std::memcpy(out->data.data(), points.data(), out->row_step);
    velodyne_->publish(std::move(out));
  }

  int still_ = 0;
  rclcpp::Publisher<CustomMsg>::SharedPtr livox_;
  rclcpp::Publisher<PointCloud2>::SharedPtr velodyne_;
  rclcpp::Publisher<Imu>::SharedPtr imu_;
  rclcpp::Subscription<PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SensorAdapter>());
  rclcpp::shutdown();
}
