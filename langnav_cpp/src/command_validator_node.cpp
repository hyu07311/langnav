// LLM 출력 → 검증 → Nav2 목표
//
//   /langnav/parsed   std_msgs/String   LLM 출력 원문 ({"place": ..., "action": ...} 이어야 함)
//   /langnav/stop     std_msgs/String   정지 (llm_parser 가 키워드로 바로 보냄, 내용은 무시)
//   /langnav/feedback std_msgs/String   JSON 이벤트: accepted / rejected / arrived / failed / stopped
//   navigate_to_pose  nav2_msgs/action  검증을 통과한 목표만 보냄
#include <cmath>
#include <memory>
#include <string>

#include <json/json.h>

#include "geometry_msgs/msg/twist.hpp"
#include "langnav_cpp/validator.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using std::placeholders::_1;

class CommandValidator : public rclcpp::Node
{
public:
  CommandValidator()
  : Node("command_validator")
  {
    const auto path = declare_parameter<std::string>("places_file", "");
    frame_ = declare_parameter<std::string>("frame", "map");
    catalog_ = langnav::Catalog::load(path);
    RCLCPP_INFO(get_logger(), "장소 %zu곳, 출입 제한 %zu곳, 금지 행동 %zu개 (%s)", catalog_.places.size(),
      catalog_.restricted.size(), catalog_.forbidden_actions.size(), path.c_str());

    nav_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    feedback_pub_ = create_publisher<std_msgs::msg::String>("/langnav/feedback", 10);
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    parsed_sub_ = create_subscription<std_msgs::msg::String>(
      "/langnav/parsed", 10, std::bind(&CommandValidator::on_parsed, this, _1));
    stop_sub_ = create_subscription<std_msgs::msg::String>(
      "/langnav/stop", 10, [this](std_msgs::msg::String::ConstSharedPtr) {stop("정지 명령");});
  }

private:
  void emit(const std::string & type, const std::string & text, const std::string & place = "")
  {
    Json::Value v;
    v["type"] = type;
    v["text"] = text;
    if (!place.empty()) {
      v["place"] = place;
    }
    v["stamp"] = now().seconds();
    Json::StreamWriterBuilder w;
    w["indentation"] = "";
    w["emitUTF8"] = true;
    std_msgs::msg::String msg;
    msg.data = Json::writeString(w, v);
    feedback_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "%s: %s %s", type.c_str(), place.c_str(), text.c_str());
  }

  void on_parsed(std_msgs::msg::String::ConstSharedPtr msg)
  {
    const auto d = langnav::validate(msg->data, catalog_);
    switch (d.verdict) {
      case langnav::Verdict::kReject:
        emit("rejected", d.reason);
        return;
      case langnav::Verdict::kStop:
        stop("정지 명령 (언어모델 해석)");
        return;
      case langnav::Verdict::kGo:
        send_goal(d.place);
        return;
    }
  }

  void send_goal(const langnav::Place & p)
  {
    if (!nav_->wait_for_action_server(std::chrono::seconds(2))) {
      emit("failed", "Nav2 가 준비되지 않음", p.name);
      return;
    }
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = frame_;
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = p.x;
    goal.pose.pose.position.y = p.y;
    const double yaw = p.yaw_deg * M_PI / 180.0;
    goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

    auto opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    const std::string name = p.name;
    opts.goal_response_callback = [this, name](const GoalHandle::SharedPtr & h) {
        if (!h) {
          emit("failed", "Nav2 가 목표를 거부함", name);
        } else {
          emit("accepted", "이동 시작", name);
        }
      };
    opts.result_callback = [this, name](const GoalHandle::WrappedResult & r) {
        switch (r.code) {
          case rclcpp_action::ResultCode::SUCCEEDED: emit("arrived", "도착", name); break;
          case rclcpp_action::ResultCode::CANCELED: break;   // stop() 이나 새 목표가 이미 알림
          default: emit("failed", "도착하지 못함", name); break;
        }
      };
    nav_->async_send_goal(goal, opts);   // 진행 중인 목표가 있으면 Nav2 가 새 목표로 바꾼다 (preempt)
  }

  void stop(const std::string & why)
  {
    nav_->async_cancel_all_goals();
    geometry_msgs::msg::Twist zero;
    for (int i = 0; i < 3; ++i) {
      cmd_pub_->publish(zero);
    }
    emit("stopped", why);
  }

  langnav::Catalog catalog_;
  std::string frame_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr feedback_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr parsed_sub_, stop_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CommandValidator>());
  rclcpp::shutdown();
  return 0;
}
