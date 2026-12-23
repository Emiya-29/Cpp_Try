#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "turtlesim/msg/pose.hpp"
#include <cmath>
// 1.添加服务头文件并创建别名
#include "chapt4_interfaces/srv/patrol.hpp"
using Patrol = chapt4_interfaces::srv::Patrol;

class TurtleController : public rclcpp::Node {
public:
  TurtleController() : Node("turtle_controller") {
    // 创建速度控制发布者
    velocity_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/turtle1/cmd_vel", 10);
    // 创建位姿订阅者
    pose_subscription_ = this->create_subscription<turtlesim::msg::Pose>(
        "/turtle1/pose", 10,
        std::bind(&TurtleController::on_pose_received_, this,
                  std::placeholders::_1));
    // 3.创建服务
    patrol_server_ = this->create_service<Patrol>(
        "patrol",
        [&](const std::shared_ptr<Patrol::Request> request,
            std::shared_ptr<Patrol::Response> response) -> void {
          // 判断巡逻点是否在模拟器边界内
          if ((0 < request->target_x && request->target_x < 12.0f)
              && (0 < request->target_y && request->target_y < 12.0f)) {
            target_x_ = request->target_x;
            target_y_ = request->target_y;
            response->result = Patrol::Response::SUCCESS;
          } else {
            response->result = Patrol::Response::FAIL;
          }
        });
  }

private:
  // 位姿接收回调：朝目标点运动
  void on_pose_received_(const turtlesim::msg::Pose::SharedPtr pose) {
    auto message = geometry_msgs::msg::Twist();
    // 1. 记录当前位置
    double current_x = pose->x;
    double current_y = pose->y;
    RCLCPP_INFO(this->get_logger(), "当前位置:(x=%f,y=%f)", current_x,
                current_y);

    // 2. 计算与目标之间的距离，以及与当前海龟朝向的角度差
    double distance = std::sqrt((target_x_ - current_x) * (target_x_ - current_x)
                                + (target_y_ - current_y) * (target_y_ - current_y));
    double angle =
        std::atan2(target_y_ - current_y, target_x_ - current_x) - pose->theta;

    // 3. 控制策略: 距离大于0.1继续运动，角度差大于0.2则原地旋转，否则直行
    if (distance > 0.01) {
      if (fabs(angle) > 0.02) {
        message.angular.z = fabs(angle);
      } else {
        // 通过比例控制器计算输出速度
        message.linear.x = k_ * distance;
      }
    }

    // 4. 限制最大值并发布消息
    if (message.linear.x > max_speed_) {
      message.linear.x = max_speed_;
    }
    velocity_publisher_->publish(message);
  }

private:
  // 2.添加 Patrol 类型服务共享指针 patrol_server_ 为成员变量
  rclcpp::Service<Patrol>::SharedPtr patrol_server_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_publisher_;

  double target_x_{10.0};  // 目标位置x
  double target_y_{10.0};  // 目标位置y
  double k_{3.0};          // 比例系数, 控制输出 = 误差 × 比例系数
  double max_speed_{3.0};  // 最大线速度
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TurtleController>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
