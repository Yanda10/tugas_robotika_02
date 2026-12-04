// ir_array_plugin.cpp
// Plugin Gazebo (ModelPlugin) yang memodelkan larik sensor IR reflektif
// (pasangan LED IR + fotodioda, misal TCRT5000) tanpa kamera.
//
// Tiap siklus:
//   1. posisi tiap sensor di dunia = pose link robot + offset sensor
//   2. pantulan lantai di bawah sensor dibaca dari peta lintasan (track.txt
//      atau gambar PGM) dan dirata-rata dalam lingkaran spot IR (19 titik sampel)
//   3. intensitas dilemahkan sesuai tinggi sensor (hukum kuadrat terbalik)
//   4. dikonversi ke nilai ADC 10-bit (0..1023) + noise Gaussian
//   5. dipublikasikan ke topic std_msgs/Float32MultiArray

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gazebo/common/common.hh>
#include <gazebo/common/SystemPaths.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include "lf_sim/track_map.hpp"

namespace lf_sim
{

class IrArrayPlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    ros_node_ = gazebo_ros::Node::Get(sdf);
    const auto logger = ros_node_->get_logger();

    // Parameter dari URDF/SDF
    const auto link_name = sdf->Get<std::string>("link_name", "base_footprint").first;
    const auto track_uri = sdf->Get<std::string>("track_uri", "model://lf_track/track.txt").first;
    const auto track_pgm = sdf->Get<std::string>("track_pgm", "").first;  // kosong = pakai track_uri
    const double track_size = sdf->Get<double>("track_size", 8.0).first;   // sisi lantai gambar (m)
    const auto topic = sdf->Get<std::string>("topic", "ir_sensors").first;
    period_ = 1.0 / sdf->Get<double>("update_rate", 100.0).first;
    spot_radius_ = sdf->Get<double>("spot_radius", 0.004).first;
    nominal_height_ = sdf->Get<double>("nominal_height", 0.010).first;
    max_height_ = sdf->Get<double>("max_height", 0.030).first;
    refl_white_ = sdf->Get<double>("reflect_white", 0.90).first;
    refl_black_ = sdf->Get<double>("reflect_black", 0.08).first;
    noise_std_ = sdf->Get<double>("noise_stddev", 15.0).first;  // satuan ADC

    link_ = model->GetLink(link_name);
    if (!link_) {
      RCLCPP_ERROR(logger, "Link '%s' tidak ditemukan di model", link_name.c_str());
      return;
    }

    // Posisi sensor relatif terhadap link: <sensor>x y z</sensor> (boleh berulang)
    if (sdf->HasElement("sensor")) {
      for (auto e = sdf->GetElement("sensor"); e; e = e->GetNextElement("sensor")) {
        std::istringstream iss(e->Get<std::string>());
        double x = 0, y = 0, z = 0;
        iss >> x >> y >> z;
        offsets_.emplace_back(x, y, z);
      }
    }
    if (offsets_.empty()) {
      RCLCPP_ERROR(logger, "Tidak ada <sensor> yang didefinisikan");
      return;
    }

    // Muat peta lintasan: gambar PGM kalau diberikan, kalau tidak track.txt
    const std::string uri = track_pgm.empty() ? track_uri : track_pgm;
    const std::string path = gazebo::common::SystemPaths::Instance()->FindFileURI(uri);
    std::string err;
    const bool ok = !path.empty() &&
      (track_pgm.empty() ? track_.Load(path, err) : track_.LoadPgm(path, track_size, err));
    if (!ok) {
      RCLCPP_ERROR(
        logger, "Gagal memuat lintasan '%s': %s (cek GAZEBO_MODEL_PATH)",
        uri.c_str(), err.c_str());
      return;
    }

    pub_ = ros_node_->create_publisher<std_msgs::msg::Float32MultiArray>(
      topic, rclcpp::QoS(10));

    update_conn_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&IrArrayPlugin::OnUpdate, this, std::placeholders::_1));

    RCLCPP_INFO(
      logger, "IR array siap: %zu sensor, %.0f Hz, lintasan %s",
      offsets_.size(), 1.0 / period_, path.c_str());
  }

private:
  void OnUpdate(const gazebo::common::UpdateInfo & info)
  {
    const double t = info.simTime.Double();
    if (t < last_pub_) {last_pub_ = -1e9;}  // simulasi di-reset
    if (t - last_pub_ < period_) {return;}
    last_pub_ = t;

    const auto pose = link_->WorldPose();
    std_msgs::msg::Float32MultiArray msg;
    msg.data.reserve(offsets_.size());
    for (const auto & off : offsets_) {
      const auto p = pose.Pos() + pose.Rot().RotateVector(off);
      msg.data.push_back(static_cast<float>(ReadAdc(p)));
    }
    pub_->publish(msg);
  }

  // Koefisien pantulan permukaan di titik (x, y). Warna abu-abu (misalnya
  // tulisan di lintasan) memantulkan sebagian, sebanding tingkat keabuannya.
  double Reflectance(double x, double y) const
  {
    if (!track_.OnFloor(x, y)) {return 0.0;}  // di luar lantai: tidak ada pantulan
    return refl_black_ + (refl_white_ - refl_black_) * track_.Gray(x, y);
  }

  double ReadAdc(const ignition::math::Vector3d & p)
  {
    const double h = p.Z();  // tinggi sensor dari lantai (lantai di z = 0)
    double adc = 0.0;
    if (h > 1e-4 && h < max_height_) {
      // Spot IR berbentuk kerucut: jari-jarinya membesar sebanding tinggi
      const double r = spot_radius_ * h / nominal_height_;
      double sum = Reflectance(p.X(), p.Y());
      int cnt = 1;
      for (int k = 0; k < 6; ++k) {
        const double a = k * M_PI / 3.0;
        sum += Reflectance(p.X() + 0.5 * r * std::cos(a), p.Y() + 0.5 * r * std::sin(a));
        ++cnt;
      }
      for (int k = 0; k < 12; ++k) {
        const double a = k * M_PI / 6.0;
        sum += Reflectance(p.X() + r * std::cos(a), p.Y() + r * std::sin(a));
        ++cnt;
      }
      const double refl = sum / cnt;
      // Intensitas pantulan turun ~ 1/h^2 di atas tinggi nominal
      const double hf = std::min(1.0, std::pow(nominal_height_ / h, 2));
      adc = 1023.0 * refl * hf;
    }
    if (noise_std_ > 0.0) {adc += noise_std_ * gauss_(rng_);}
    return std::clamp(adc, 0.0, 1023.0);
  }

  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_;
  gazebo::event::ConnectionPtr update_conn_;
  gazebo::physics::LinkPtr link_;
  std::vector<ignition::math::Vector3d> offsets_;
  TrackMap track_;

  double period_{0.01}, last_pub_{-1e9};
  double spot_radius_{0.004}, nominal_height_{0.01}, max_height_{0.03};
  double refl_white_{0.9}, refl_black_{0.08}, noise_std_{15.0};
  std::mt19937 rng_{42};
  std::normal_distribution<double> gauss_{0.0, 1.0};
};

GZ_REGISTER_MODEL_PLUGIN(IrArrayPlugin)

}  // namespace lf_sim
