// 움직이는 장애물 — Gazebo 모델 하나를 두 점 사이에서 일정 속도로 왕복시킨다 (사람이 지나가는 상황 모사)
// 월드에 gazebo_ros_state 플러그인(/gazebo/set_entity_state)이 있어야 한다.
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "gazebo_msgs/srv/set_entity_state.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class MovingObstacle : public rclcpp::Node
{
public:
  MovingObstacle()
  : Node("moving_obstacle")
  {
    entity_ = declare_parameter<std::string>("entity", "walker");
    auto a = declare_parameter<std::vector<double>>("start", {0.0, 0.0});
    auto b = declare_parameter<std::vector<double>>("end", {1.0, 0.0});
    speed_ = declare_parameter<double>("speed", 0.4);    // m/s (사람 걷는 속도보다 느리게)
    ax_ = a.at(0); ay_ = a.at(1); bx_ = b.at(0); by_ = b.at(1);
    len_ = std::hypot(bx_ - ax_, by_ - ay_);
    cli_ = create_client<gazebo_msgs::srv::SetEntityState>("/gazebo/set_entity_state");
    t0_ = now();
    timer_ = create_wall_timer(50ms, [this] {tick();});
  }

private:
  void tick()
  {
    if (!cli_->service_is_ready() || len_ <= 0.0) {
      return;
    }
    // 삼각파: 0 → len → 0 ...
    const double s = std::fmod(speed_ * (now() - t0_).seconds(), 2.0 * len_);
    const double u = (s <= len_ ? s : 2.0 * len_ - s) / len_;
    auto req = std::make_shared<gazebo_msgs::srv::SetEntityState::Request>();
    req->state.name = entity_;
    req->state.pose.position.x = ax_ + u * (bx_ - ax_);
    req->state.pose.position.y = ay_ + u * (by_ - ay_);
    req->state.pose.position.z = 0.5;
    req->state.pose.orientation.w = 1.0;
    req->state.reference_frame = "world";
    cli_->async_send_request(req);
  }

  std::string entity_;
  double ax_, ay_, bx_, by_, len_, speed_;
  rclcpp::Time t0_;
  rclcpp::Client<gazebo_msgs::srv::SetEntityState>::SharedPtr cli_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MovingObstacle>());
  rclcpp::shutdown();
  return 0;
}
