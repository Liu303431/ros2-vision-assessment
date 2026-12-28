// A3、A4 和 B1 共用 run()。视觉任务通过 serve() 请求让开视野和抓取。
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

using namespace std::chrono_literals;
using Trajectory = control_msgs::action::FollowJointTrajectory;
using Switch = std_srvs::srv::SetBool;
using Seal = std_msgs::msg::Bool;
using JointState = sensor_msgs::msg::JointState;
using Angles = std::array<double, 4>;

class Pickup : public rclcpp::Node {
public:
  Pickup() : Node("pickup_cpp") {
    arm_ = rclcpp_action::create_client<Trajectory>(this, "/arm/follow_joint_trajectory");
    suction_ = create_client<Switch>("/suction/set");
    // 插件只在初始化和状态变化时发布。后加入的订阅者也要收到最近一次状态。
    seal_sub_ = create_subscription<Seal>("/suction/sealed", rclcpp::QoS(1).transient_local(),
      [this](const Seal &msg) {
        if (sealed_ && !msg.data) seal_lost_ = true;
        sealed_ = msg.data;
        received_seal_ = true;
        RCLCPP_INFO(get_logger(), "/suction/sealed = %s", sealed_ ? "True" : "False");
      });

    // 本地脚本设置 SIM_OUTPUT，桌面上直接运行 ros2 run 时无需写入文件。
    const char *folder = std::getenv("SIM_OUTPUT");
    if (folder && *folder) {
      log_.exceptions(std::ios::failbit | std::ios::badbit);
      log_.open(std::string(folder) + "/joints.csv");
      log_ << "time,arm1,arm2,arm3,arm4,sealed\n" << std::setprecision(17);
      joints_sub_ = create_subscription<JointState>("/joint_states", rclcpp::SensorDataQoS(),
        [this](const JointState &msg) { record_joints(msg); });
    }
    executor_.add_node(get_node_base_interface());
  }

  void run(bool return_home = false) {
    check_ready();
    seal_lost_ = false;
    // 固定抓取从正前方开始。视觉任务先从侧方回正。
    if (return_home) pose({0.0, 0.0, 0.0, 0.0});

    // 关节 1～4 的目标角，单位为 rad。接近和抬升使用同一组角度。
    const Angles lifted{0.0, 0.626355, -0.714104, 1.658546};
    const Angles lowered{0.0, 0.826116, -0.306209, 1.050890};
    pose(lifted);
    pose(lowered);
    set_suction(true);
    if (!wait_for_feedback(sealed_)) {
      if (rclcpp::ok()) set_suction(false);
      throw std::runtime_error("Seal timeout. Inspect gap and positioning");
    }
    pose(lifted);
    executor_.spin_some();
    if (!sealed_ || seal_lost_) throw std::runtime_error("Seal lost during lift");
    RCLCPP_INFO(get_logger(), "Lift finished with seal active");
  }

  void serve() {
    using Trigger = std_srvs::srv::Trigger;
    using Server = rclcpp::Service<Trigger>;
    Server::SharedPtr active;
    std::shared_ptr<rmw_request_id_t> request_id;

    // 回调只接单。等它返回后再执行轨迹，避免在同一个执行器里嵌套 spin。
    auto enqueue = [&](Server::SharedPtr service, std::shared_ptr<rmw_request_id_t> id,
                       Trigger::Request::SharedPtr) {
      if (active) {
        Trigger::Response busy;
        busy.success = false;
        busy.message = "Arm busy";
        service->send_response(*id, busy);
        return;
      }
      active = service;
      request_id = id;
    };
    auto park = create_service<Trigger>("/pickup/park", enqueue);
    auto grasp = create_service<Trigger>("/pickup/grasp", enqueue);
    RCLCPP_INFO(get_logger(), "Ready for /pickup/park and /pickup/grasp");
    while (rclcpp::ok()) {
      executor_.spin_once(100ms);
      if (!active) continue;
      Trigger::Response response;
      try {
        if (active == park) {
          check_ready();
          pose({-1.57, 0.0, 0.0, 0.0});
          response.message = "Arm parked";
        } else {
          run(true);
          response.message = "Lift finished with seal active";
        }
        response.success = true;
      } catch (const std::exception &error) {
        response.success = false;
        response.message = error.what();
        RCLCPP_ERROR(get_logger(), "%s", error.what());
      }
      if (log_.is_open()) log_.flush();
      if (rclcpp::ok()) active->send_response(*request_id, response);
      active.reset();
    }
  }

private:
  void check_ready() {
    if (!arm_->wait_for_action_server(20s)) throw std::runtime_error("Arm controller unavailable");
    if (!suction_->wait_for_service(10s)) throw std::runtime_error("Suction service unavailable");
    // 处理已到达的消息，避免把上一次任务留下的密封状态当成本次抓取成功。
    executor_.spin_some();
    if (!wait_for_feedback(received_seal_)) throw std::runtime_error("Missing initial /suction/sealed");
    if (sealed_) throw std::runtime_error("Already sealed. Reset the pickup scene first");
  }

  // Action 分两步检查。先确认目标被接受，再确认轨迹执行成功。
  void pose(const Angles &angles) {
    Trajectory::Goal goal;
    goal.trajectory.joint_names = joint_names_;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(angles.begin(), angles.end());
    point.time_from_start.sec = 3;
    goal.trajectory.points.push_back(point);

    auto accepted = arm_->async_send_goal(goal);
    if (executor_.spin_until_future_complete(accepted, 10s) != rclcpp::FutureReturnCode::SUCCESS)
      throw std::runtime_error("No trajectory goal response");
    auto handle = accepted.get();
    if (!handle) throw std::runtime_error("Trajectory rejected");

    auto done = arm_->async_get_result(handle);
    if (executor_.spin_until_future_complete(done, 30s) != rclcpp::FutureReturnCode::SUCCESS) {
      if (rclcpp::ok()) {
        auto cancel = arm_->async_cancel_goal(handle);
        executor_.spin_until_future_complete(cancel, 2s);
      }
      throw std::runtime_error("Trajectory did not finish");
    }
    auto result = done.get();
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result ||
        result.result->error_code != Trajectory::Result::SUCCESSFUL)
      throw std::runtime_error("Trajectory failed: " +
        (result.result ? result.result->error_string : std::string("missing result")));
    RCLCPP_INFO(get_logger(), "Trajectory completed [%.6f, %.6f, %.6f, %.6f]",
                angles[0], angles[1], angles[2], angles[3]);
  }

  // Service 只确认开关请求，是否吸住要看 Topic。
  void set_suction(bool enabled) {
    auto request = std::make_shared<Switch::Request>();
    request->data = enabled;
    auto reply = suction_->async_send_request(request);
    if (executor_.spin_until_future_complete(reply, 5s) != rclcpp::FutureReturnCode::SUCCESS) {
      suction_->remove_pending_request(reply);
      throw std::runtime_error("Suction service timeout");
    }
    if (!reply.get()->success) throw std::runtime_error("Suction request failed");
  }

  // 引用让循环每次都读到回调更新后的成员。首次等收到消息，开启后等密封。
  bool wait_for_feedback(const bool &ready) {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (ready) return true;
      executor_.spin_once(100ms);
    }
    return false;
  }

  void record_joints(const JointState &msg) {
    Angles positions;
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      auto it = std::find(msg.name.begin(), msg.name.end(), joint_names_[i]);
      const auto index = static_cast<size_t>(it - msg.name.begin());
      if (it == msg.name.end() || index >= msg.position.size()) return;
      positions[i] = msg.position[index];
    }
    log_ << rclcpp::Time(msg.header.stamp).seconds();
    for (double angle : positions) log_ << ',' << angle;
    log_ << ',' << (received_seal_ ? (sealed_ ? "True" : "False") : "") << '\n';
  }

  const std::vector<std::string> joint_names_{
    "arm_1_joint", "arm_2_joint", "arm_3_joint", "arm_4_joint"};
  bool received_seal_ = false;
  bool sealed_ = false;
  bool seal_lost_ = false;
  std::ofstream log_;
  rclcpp_action::Client<Trajectory>::SharedPtr arm_;
  rclcpp::Client<Switch>::SharedPtr suction_;
  rclcpp::Subscription<Seal>::SharedPtr seal_sub_;
  rclcpp::Subscription<JointState>::SharedPtr joints_sub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<Pickup>();
    if (node->declare_parameter<bool>("serve", false)) {
      node->serve();
    } else {
      node->run();
    }
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("pickup_cpp"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
