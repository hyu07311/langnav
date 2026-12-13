// 오도메트리 오차 주입 — 바퀴 미끄러짐 · 엔코더 오차 모사
//
// Gazebo diff-drive 가 내는 참값 /odom_raw 의 매 주기 이동량(전진 d, 회전 dθ)에 오차를 넣고 다시 적분해
// /odom 과 TF odom → base_footprint 를 발행한다 (diff-drive 플러그인의 TF 발행은 꺼 둠).
//
//   d'  = d  · (1 + lin_scale_bias) + N(0, (lin_noise · |d|)²)                    전진 배율 편향 + 비례 잡음
//   dθ' = dθ · (1 + ang_scale_bias) + N(0, (ang_noise · |dθ|)²) + N(0, (slip_yaw · |d|)²)   회전 편향 + 잡음 + 미끄러짐
//
// 파라미터가 모두 0 이면 참값을 그대로 통과시킨다 (무노이즈 조건도 같은 구성으로 비교).
#include <cmath>
#include <memory>
#include <random>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace
{
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}
}  // namespace

class OdomNoise : public rclcpp::Node
{
public:
  OdomNoise()
  : Node("odom_noise"), rng_(static_cast<unsigned>(declare_parameter<int>("seed", 0)))
  {
    lin_bias_ = declare_parameter<double>("lin_scale_bias", 0.0);
    ang_bias_ = declare_parameter<double>("ang_scale_bias", 0.0);
    lin_noise_ = declare_parameter<double>("lin_noise", 0.0);
    ang_noise_ = declare_parameter<double>("ang_noise", 0.0);
    slip_yaw_ = declare_parameter<double>("slip_yaw", 0.0);
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom_raw", 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_raw(*m);});
    RCLCPP_INFO(get_logger(), "배율 편향 lin %.3f ang %.3f, 잡음 lin %.3f ang %.3f, 미끄러짐 %.3f rad/m",
      lin_bias_, ang_bias_, lin_noise_, ang_noise_, slip_yaw_);
  }

private:
  double gauss(double sigma)
  {
    if (sigma <= 0.0) {
      return 0.0;
    }
    return std::normal_distribution<double>(0.0, sigma)(rng_);
  }

  void on_raw(const nav_msgs::msg::Odometry & raw)
  {
    const double rx = raw.pose.pose.position.x, ry = raw.pose.pose.position.y;
    const double rth = yaw_of(raw.pose.pose.orientation);
    if (!has_prev_) {
      x_ = rx; y_ = ry; th_ = rth;
      has_prev_ = true;
    } else {
      // 참값 이동량을 몸체 기준으로 (전진 d, 회전 dθ)
      const double dx = rx - px_, dy = ry - py_;
      const double d = std::cos(pth_) * dx + std::sin(pth_) * dy;
      const double dth = wrap(rth - pth_);
      const double dn = d * (1.0 + lin_bias_) + gauss(lin_noise_ * std::fabs(d));
      const double dthn = dth * (1.0 + ang_bias_) + gauss(ang_noise_ * std::fabs(dth)) +
        gauss(slip_yaw_ * std::fabs(d));
      x_ += dn * std::cos(th_ + dthn / 2.0);
      y_ += dn * std::sin(th_ + dthn / 2.0);
      th_ = wrap(th_ + dthn);
    }
    px_ = rx; py_ = ry; pth_ = rth;

    nav_msgs::msg::Odometry out = raw;
    out.header.frame_id = odom_frame_;
    out.child_frame_id = base_frame_;
    out.pose.pose.position.x = x_;
    out.pose.pose.position.y = y_;
    out.pose.pose.orientation.x = out.pose.pose.orientation.y = 0.0;
    out.pose.pose.orientation.z = std::sin(th_ / 2.0);
    out.pose.pose.orientation.w = std::cos(th_ / 2.0);
    out.twist.twist.linear.x *= (1.0 + lin_bias_);
    out.twist.twist.angular.z *= (1.0 + ang_bias_);
    pub_->publish(out);

    geometry_msgs::msg::TransformStamped t;
    t.header = out.header;
    t.child_frame_id = base_frame_;
    t.transform.translation.x = x_;
    t.transform.translation.y = y_;
    t.transform.rotation = out.pose.pose.orientation;
    tf_->sendTransform(t);
  }

  std::mt19937 rng_;
  double lin_bias_, ang_bias_, lin_noise_, ang_noise_, slip_yaw_;
  std::string odom_frame_, base_frame_;
  bool has_prev_{false};
  double x_{0}, y_{0}, th_{0}, px_{0}, py_{0}, pth_{0};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomNoise>());
  rclcpp::shutdown();
  return 0;
}
