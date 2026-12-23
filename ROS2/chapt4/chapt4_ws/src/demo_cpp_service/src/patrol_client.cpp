#include <cstdlib>
#include <ctime>
#include "rclcpp/rclcpp.hpp"
#include "chapt4_interfaces/srv/patrol.hpp"
#include <chrono>
using namespace std::chrono_literals;
using Patrol = chapt4_interfaces::srv::Patrol;

class PatrolClient : public rclcpp::Node {
public:
  PatrolClient() : Node("patrol_client") {
    patrol_client_ = this->create_client<Patrol>("patrol");
    timer_ = this->create_wall_timer(10s, std::bind(&PatrolClient::timer_callback, this));
    srand(time(NULL));  // 初始化随机数种子
  }

  void timer_callback() {
    // 等待服务可用
    if(!patrol_client_->wait_for_service(1s)){
      RCLCPP_WARN(this->get_logger(), "服务未上线！");
      return;
    }
    // 构造请求，生成0~12随机坐标
    auto req = std::make_shared<Patrol::Request>();
    req->target_x = rand() % 120 / 10.0f;
    req->target_y = rand() % 120 / 10.0f;
    RCLCPP_INFO(this->get_logger(), "请求目标点：x=%.2f,y=%.2f",req->target_x,req->target_y);
    // 异步发送请求
    auto future = patrol_client_->async_send_request(req,
      [this](rclcpp::Client<Patrol>::SharedFuture future){
        auto res = future.get();
        if(res->result == Patrol::Response::SUCCESS){
          RCLCPP_INFO(this->get_logger(), "目标点合法，成功！");
        }else{
          RCLCPP_ERROR(this->get_logger(), "目标点越界，失败！");
        }
      });
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Client<Patrol>::SharedPtr patrol_client_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PatrolClient>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
