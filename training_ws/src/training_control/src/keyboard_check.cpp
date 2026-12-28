// A2 自测：只给官方键盘程序发按键，用三个 ROS 话题独立检查运动结果。
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <pty.h>
#include <sys/wait.h>
#include <unistd.h>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Command = geometry_msgs::msg::TwistStamped;
using Odometry = nav_msgs::msg::Odometry;
using Joints = sensor_msgs::msg::JointState;

// 子进程从伪终端读取按键，自行发布 /base/cmd_vel。先创建它，再启动 ROS 线程。
class OfficialKeyboard {
  int terminal_;
  pid_t pid_;

public:
  explicit OfficialKeyboard(const std::string &log) {
    pid_ = forkpty(&terminal_, nullptr, nullptr, nullptr);
    if (pid_ < 0) throw std::runtime_error("Cannot create keyboard terminal");
    if (pid_ == 0) {
      if (!std::freopen(log.c_str(), "w", stdout) || dup2(STDOUT_FILENO, STDERR_FILENO) < 0)
        _exit(126);
      execl("/opt/ros/jazzy/lib/teleop_twist_keyboard/teleop_twist_keyboard",
            "teleop_twist_keyboard", "--ros-args", "-p", "stamped:=true",
            "-p", "use_sim_time:=true", "-p", "speed:=0.22", "-p", "turn:=1.2",
            "-r", "cmd_vel:=/base/cmd_vel", static_cast<char *>(nullptr));
      std::perror("teleop_twist_keyboard");
      _exit(127);
    }
  }

  OfficialKeyboard(const OfficialKeyboard &) = delete;
  OfficialKeyboard &operator=(const OfficialKeyboard &) = delete;

  void send(char key) const {
    if (write(terminal_, &key, 1) != 1) throw std::runtime_error("Keyboard input failed");
  }

  ~OfficialKeyboard() {
    // 正常和异常退出都发 Ctrl+C，让官方程序有机会先发布零速。
    const auto sent = write(terminal_, "\x03", 1);
    if (sent == 1) {
      for (int i = 0; i < 100; ++i) {
        const auto status = waitpid(pid_, nullptr, WNOHANG);
        if (status == pid_ || (status < 0 && errno == ECHILD)) {
          close(terminal_);
          return;
        }
        std::this_thread::sleep_for(20ms);
      }
    }
    close(terminal_);
    kill(pid_, SIGKILL);
    while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
  }
};

struct Sample {
  std::string key;
  double v_cmd, w_cmd, v_odom, w_odom;
  std::array<double, 4> wheels;
};

// JointState 中各关节的排列顺序可能变化，先按名字找下标，再读取对应轮速。
double wheel_speed(const Joints &joints, const std::string &name) {
  const auto it = std::find(joints.name.begin(), joints.name.end(), name);
  const auto index = static_cast<size_t>(it - joints.name.begin());
  if (it == joints.name.end() || index >= joints.velocity.size())
    throw std::runtime_error("Missing velocity for " + name);
  return joints.velocity[index];
}

void verify(const std::vector<Sample> &rows) {
  for (const std::string key : {"i", ",", "j", "l"}) {
    double peak = 0;
    for (const auto &row : rows) {
      if (row.key != key) continue;
      double speed = (key == "i" || key == ",") ? row.v_odom : row.w_odom;
      if (key == "," || key == "l") speed = -speed;
      peak = std::max(peak, speed);
    }
    std::cout << key << " peak = " << peak << std::endl;
    if (peak <= 0.1) throw std::runtime_error("No motion for key " + key);
  }
  for (const std::string key : {"k", "silence"}) {
    const auto last = std::find_if(rows.rbegin(), rows.rend(),
        [&key](const Sample &row) { return row.key == key; });
    if (last == rows.rend()) throw std::runtime_error("No samples for " + key);
    std::cout << key << " v_cmd=" << last->v_cmd << " v_odom=" << last->v_odom
              << " w_odom=" << last->w_odom << std::endl;
    const auto stopped = [](double v) { return std::abs(v) < 0.03; };
    if (!stopped(last->v_odom) || !stopped(last->w_odom) ||
        !std::all_of(last->wheels.begin(), last->wheels.end(), stopped))
      throw std::runtime_error("Base did not stop during " + key);
    if (key == "k" && (last->v_cmd != 0.0 || last->w_cmd != 0.0))
      throw std::runtime_error("Expected a zero command after k");
    if (key == "silence" && !(last->v_cmd > 0.1))
      throw std::runtime_error("Expected cached forward command during silence");
  }
}

void test(const OfficialKeyboard &keyboard, const std::string &folder) {
  auto node = std::make_shared<rclcpp::Node>("keyboard_check");
  RCLCPP_INFO(node->get_logger(), "C++ check using official teleop_twist_keyboard");
  Command::ConstSharedPtr cmd;
  Odometry::ConstSharedPtr odom;
  Joints::ConstSharedPtr joints;
  const auto qos = rclcpp::SensorDataQoS();
  auto sub_cmd = node->create_subscription<Command>("/base/cmd_vel", qos,
      [&](Command::ConstSharedPtr msg) { cmd = msg; });
  auto sub_odom = node->create_subscription<Odometry>("/base/odom", qos,
      [&](Odometry::ConstSharedPtr msg) { odom = msg; });
  auto sub_joints = node->create_subscription<Joints>("/joint_states", qos,
      [&](Joints::ConstSharedPtr msg) { joints = msg; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  std::ofstream csv(folder + "/drive.csv");
  csv.exceptions(std::ios::badbit | std::ios::failbit);
  csv << "time,key,v_cmd,w_cmd,v_odom,w_odom,fl,rl,fr,rr\n" << std::setprecision(17);
  std::vector<Sample> rows;
  int64_t last_stamp = -1;
  struct Stage { std::string key; std::chrono::milliseconds duration; };
  const Stage stages[] = {
    {"", 1300ms}, {"i", 1250ms}, {"k", 450ms}, {",", 850ms}, {"k", 450ms},
    {"j", 1150ms}, {"k", 450ms}, {"l", 1150ms}, {"k", 450ms}, {"i", 900ms}, {"silence", 1350ms}
  };
  for (const auto &[key, duration] : stages) {
    auto next_key = Clock::now();
    const auto end = next_key + duration;
    while (Clock::now() < end) {
      if (!rclcpp::ok()) throw std::runtime_error("Keyboard test interrupted");
      // k 主动发零速，silence 阶段完全不发键，cmd 仍保存上次指令。
      if (key.size() == 1 && Clock::now() >= next_key) {
        keyboard.send(key[0]);
        next_key += 140ms;
      }
      executor.spin_once(20ms);
      if (!cmd || !odom || !joints) continue;
      const auto stamp = rclcpp::Time(odom->header.stamp).nanoseconds();
      if (stamp == last_stamp) continue;
      last_stamp = stamp;
      const auto &twist = odom->twist.twist;
      Sample row{key, cmd->twist.linear.x, cmd->twist.angular.z, twist.linear.x, twist.angular.z,
                 {wheel_speed(*joints, "front_left_wheel_joint"),
                  wheel_speed(*joints, "rear_left_wheel_joint"),
                  wheel_speed(*joints, "front_right_wheel_joint"),
                  wheel_speed(*joints, "rear_right_wheel_joint")}};
      rows.push_back(row);
      csv << stamp * 1e-9 << ',' << (key == "," ? "\",\"" : key) << ','
          << row.v_cmd << ',' << row.w_cmd << ',' << row.v_odom << ',' << row.w_odom;
      for (double wheel : row.wheels) csv << ',' << wheel;
      csv << '\n';
    }
  }
  csv.close();
  verify(rows);
}

int main(int argc, char **argv) {
  const char *folder = std::getenv("SIM_OUTPUT");
  if (!folder || !*folder) {
    std::cerr << "Use bash run.sh keyboard to set SIM_OUTPUT.\n";
    return 1;
  }
  try {
    OfficialKeyboard keyboard(std::string(folder) + "/official.log");
    rclcpp::init(argc, argv);
    test(keyboard, folder);
    rclcpp::shutdown();
  } catch (const std::exception &e) {
    std::cerr << "Keyboard test failed: " << e.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
  return 0;
}
