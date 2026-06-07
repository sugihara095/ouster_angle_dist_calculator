#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <cmath>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <vector>

#include "lio_sam_ouster/ouster_point_type.hpp"

using PointT = OusterPointXYZIRTPose;

class AngleDistCalculatorNode : public rclcpp::Node
{
public:
  AngleDistCalculatorNode()
  : Node("ouster_angle_dist_calculator")
  {
    this->declare_parameter<std::string>("input_pcd", "");
    this->declare_parameter<std::string>("output_pcd", "");

    this->get_parameter("input_pcd", input_path_);
    this->get_parameter("output_pcd", output_path_);

    if (input_path_.empty() || output_path_.empty()) {
      RCLCPP_ERROR(this->get_logger(), "Parameters 'input_pcd' and 'output_pcd' are required.");
      return;
    }

    initIntrinsics();
  }

  void run()
  {
    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
    if (pcl::io::loadPCDFile<PointT>(input_path_, *cloud) == -1) {
      RCLCPP_ERROR(this->get_logger(), "Failed to read %s", input_path_.c_str());
      return;
    }
    RCLCPP_INFO(this->get_logger(), "Loaded %zu points. Calculating angle with Ring Intrinsics...", cloud->size());

    for (auto &pt : cloud->points) {
      if (pt.ring >= beam_altitude_angles.size()) continue;

      // 1. Ouster内部パラメータから、そのリングの仰角(alpha)と方位角オフセット(delta)を取得
      float alpha = beam_altitude_angles[pt.ring];
      float delta = beam_azimuth_angles[pt.ring];

      // 2. マップ座標系におけるLiDARの姿勢(q_l2m)と位置(t_map)を再現
      // 点群の各点に保存されている姿勢情報を読み出す
      Eigen::Quaternionf q_l2m(pt.qw_incident_angle, pt.qx_refl_corrected, pt.qy_int_corrected, pt.qz_dist_to_lidar);
      Eigen::Vector3f p_map(pt.x, pt.y, pt.z);
      Eigen::Vector3f t_map(pt.lidar_x, pt.lidar_y, pt.lidar_z);

      // 3. マップ座標系の点をLiDARローカル座標系へ変換
      Eigen::Vector3f p_lidar = q_l2m.inverse() * (p_map - t_map);

      // 4. 水平方位角(psi)の算出
      // 点群の(x, y)座標から、その点がセンサーから見てどの水平方向にあるかを計算
      float psi = std::atan2(p_lidar.y(), p_lidar.x()); 

      // 5. ビームの出射起点(b_origin_lidar)の算出
      // Ouster特有の出射軸オフセット(L_offset)を考慮
      Eigen::Vector3f b_origin_lidar(L_offset * std::cos(psi), L_offset * std::sin(psi), 0.0f);

      // 6. ビームの方向ベクトル(beam_dir_lidar)を構成
      // Z方向（垂直成分）はリング固有のalphaを優先し、
      // 水平方向は点の方位psiに、リング固有のオフセットdeltaを加えたものを使用
      Eigen::Vector3f beam_dir_lidar(
        std::cos(alpha) * std::cos(psi + delta),
        std::cos(alpha) * std::sin(psi + delta),
        std::sin(alpha)
      );

      // 7. ベクトルをマップ座標系へ変換
      Eigen::Vector3f beam_dir_map = q_l2m * beam_dir_lidar;
      Eigen::Vector3f b_origin_map = q_l2m * b_origin_lidar + t_map;
      
      // LiDAR原点（オフセット考慮後）から点までの実際の距離を再計算
      pt.qz_dist_to_lidar = (p_map - b_origin_map).norm();

      // 8. 入射角(Incident Angle)の算出
      // 面の法線ベクトル(normal)を取得
      Eigen::Vector3f normal(pt.normal_x, pt.normal_y, pt.normal_z);
      float n_norm = normal.norm();

      if (n_norm > 1e-6f) {
        // ビーム方向と法線ベクトルの内積から入射角thetaを算出
        // cos(theta) = |v・n| / (|v|*|n|)
        float cos_theta = std::abs(beam_dir_map.dot(normal)) / n_norm;
        if (cos_theta > 1.0f) cos_theta = 1.0f;
        pt.qw_incident_angle = std::acos(cos_theta);
      } else {
        // 法線が正しく推定できていない場合は0とする
        pt.qw_incident_angle = 0.0f;
      }

      // ワーク用に使っていたフィールドを初期化
      pt.qy_int_corrected = 0.0f;
      pt.qx_refl_corrected = 0.0f;
    }

    if (pcl::io::savePCDFileBinary<PointT>(output_path_, *cloud) == -1) {
      RCLCPP_ERROR(this->get_logger(), "Failed to write %s", output_path_.c_str());
      return;
    }
    RCLCPP_INFO(this->get_logger(), "Saved processed PCD to %s", output_path_.c_str());
  }

private:
  std::string input_path_, output_path_;
  const float L_offset = 0.012163f;
  std::vector<float> beam_altitude_angles;
  std::vector<float> beam_azimuth_angles;

  void initIntrinsics() {
    auto d2r = [](float d) { return d * M_PI / 180.0; };
    beam_altitude_angles = {
      d2r(16.322), d2r(14.151), d2r(12.024), d2r(9.926),
      d2r(7.839),  d2r(5.756),  d2r(3.675),  d2r(1.605),
      d2r(-0.481), d2r(-2.486), d2r(-4.646), d2r(-6.730),
      d2r(-8.821), d2r(-10.926),d2r(-13.048),d2r(-15.201)
    };
    beam_azimuth_angles = {
      d2r(-1.241), d2r(-1.193), d2r(-1.167), d2r(-1.132),
      d2r(-1.097), d2r(-1.078), d2r(-1.047), d2r(-1.016),
      d2r(-0.987), d2r(-1.006), d2r(-0.951), d2r(-0.918),
      d2r(-0.894), d2r(-0.882), d2r(-0.866), d2r(-0.845)
    };
  }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<AngleDistCalculatorNode>();
  node->run();
  rclcpp::shutdown();
  return 0;
}
