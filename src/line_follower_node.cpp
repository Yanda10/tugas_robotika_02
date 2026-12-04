// line_follower_node.cpp
// Kontroler PID line follower.
// Masukan : /ir_sensors (Float32MultiArray, nilai ADC 0..1023, indeks 0 = paling kiri)
// Keluaran: /cmd_vel (Twist) dan /lf/error (Float32, error posisi garis dalam meter)

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

class LineFollower : public rclcpp::Node
{
public:
  LineFollower()
  : Node("line_follower")
  {
    declare_parameter("base_speed", 0.15);   // m/s
    declare_parameter("min_speed", 0.05);    // m/s
    declare_parameter("kp", 60.0);
    declare_parameter("ki", 0.0);
    declare_parameter("kd", 1.5);
    declare_parameter("max_turn", 4.0);      // rad/s
    declare_parameter("white_level", 900.0); // ADC di lantai putih
    declare_parameter("black_level", 100.0); // ADC di garis hitam
    declare_parameter("sensor_spacing", 0.02);  // m
    declare_parameter("lost_threshold", 0.2);
    declare_parameter("search_turn", 2.0);   // rad/s
    declare_parameter("gap_center", 0.012);  // |error| di bawah ini = garis di tengah (m)
    declare_parameter("gap_max", 0.25);      // jarak maks menyeberang celah (m)
    declare_parameter("gap_speed", 0.7);     // kecepatan saat menyeberang (x base_speed)
    LoadParams();

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    err_pub_ = create_publisher<std_msgs::msg::Float32>("lf/error", 10);
    sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "ir_sensors", 10,
      std::bind(&LineFollower::OnIr, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Line follower siap (Kp=%.1f Ki=%.1f Kd=%.2f)", kp_, ki_, kd_);
  }

private:
  // Dibaca ulang tiap siklus, jadi "ros2 param set" langsung berpengaruh
  void LoadParams()
  {
    base_speed_ = get_parameter("base_speed").as_double();
    min_speed_ = get_parameter("min_speed").as_double();
    kp_ = get_parameter("kp").as_double();
    ki_ = get_parameter("ki").as_double();
    kd_ = get_parameter("kd").as_double();
    max_turn_ = get_parameter("max_turn").as_double();
    white_ = get_parameter("white_level").as_double();
    black_ = get_parameter("black_level").as_double();
    spacing_ = get_parameter("sensor_spacing").as_double();
    lost_th_ = get_parameter("lost_threshold").as_double();
    search_turn_ = get_parameter("search_turn").as_double();
    gap_center_ = get_parameter("gap_center").as_double();
    gap_max_ = get_parameter("gap_max").as_double();
    gap_speed_ = get_parameter("gap_speed").as_double();
  }

  void OnIr(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
  {
    const size_t n = msg->data.size();
    if (n == 0) {return;}
    LoadParams();

    const rclcpp::Time now = this->now();
    const double dt = has_last_ ? (now - last_time_).seconds() : 0.0;
    last_time_ = now;
    has_last_ = true;

    // 1. Normalisasi: d = 0 (putih) .. 1 (hitam)
    // 2. Posisi garis = rata-rata berbobot posisi lateral sensor
    double sum_d = 0.0, sum_dy = 0.0, max_d = 0.0;
    for (size_t i = 0; i < n; ++i) {
      const double d = std::clamp((white_ - msg->data[i]) / (white_ - black_), 0.0, 1.0);
      const double y = ((n - 1) / 2.0 - static_cast<double>(i)) * spacing_;  // +y = kiri
      sum_d += d;
      sum_dy += d * y;
      max_d = std::max(max_d, d);
    }

    geometry_msgs::msg::Twist cmd;
    if (max_d < lost_th_) {
      integral_ = 0.0;
      if (std::fabs(last_error_) < gap_center_ && gap_dist_ < gap_max_) {
        // Garis hilang saat robot lurus di tengah garis = celah (logo kapasitor):
        // jalan lurus menyeberang, jarak ditempuh dihitung dari perintah kecepatan
        cmd.linear.x = gap_speed_ * base_speed_;
        cmd.angular.z = 0.0;
        if (dt > 0.0 && dt < 0.5) {gap_dist_ += cmd.linear.x * dt;}
      } else {
        // Garis benar-benar hilang: berputar ke sisi terakhir garis terlihat
        cmd.linear.x = 0.0;
        cmd.angular.z = last_side_ * search_turn_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Garis hilang, mencari...");
      }
    } else {
      gap_dist_ = 0.0;
      const double e = sum_dy / sum_d;  // > 0: garis di kiri robot
      double deriv = 0.0;
      if (dt > 0.0 && dt < 0.5) {
        integral_ = std::clamp(integral_ + e * dt, -0.05, 0.05);  // anti-windup
        deriv = (e - last_error_) / dt;
      }
      const double w = kp_ * e + ki_ * integral_ + kd_ * deriv;
      cmd.angular.z = std::clamp(w, -max_turn_, max_turn_);

      // Melambat saat error besar (di tikungan)
      const double half_span = (n - 1) / 2.0 * spacing_;
      cmd.linear.x = std::max(min_speed_, base_speed_ * (1.0 - 0.6 * std::fabs(e) / half_span));
      last_error_ = e;
      if (std::fabs(e) > 0.005) {last_side_ = (e > 0.0) ? 1.0 : -1.0;}

      std_msgs::msg::Float32 em;
      em.data = static_cast<float>(e);
      err_pub_->publish(em);
    }
    cmd_pub_->publish(cmd);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr err_pub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_;

  double base_speed_, min_speed_, kp_, ki_, kd_, max_turn_;
  double white_, black_, spacing_, lost_th_, search_turn_;
  double gap_center_, gap_max_, gap_speed_;
  double integral_{0.0}, last_error_{0.0}, last_side_{1.0}, gap_dist_{0.0};
  rclcpp::Time last_time_;
  bool has_last_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LineFollower>());
  rclcpp::shutdown();
  return 0;
}
