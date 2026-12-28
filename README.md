# ROS 2 移动机器人考核 · 视觉感知方向

四轮差速底盘接受官方键盘指令，四轴机械臂通过吸盘拾取物资。视觉任务从默认入口起步，利用 RGB-D 画面识别工具块，闭环调整底盘并停车。演示可选对准后抓取。

**[仿真视频 · 约 57 秒](learning/demo.mp4)**　[训练配置](training_ws/src/training_vision/training/config.json) · [逐轮训练记录](outputs/training.csv) · [模型文件](training_ws/src/training_vision/model/) · [评估结果](outputs/metrics.json)

视频由早期版本的仿真画面和对应日志合成。键盘输入由程序发送给官方键盘节点。视频展示键盘控制、断发停车、固定抓取、四类检测和视觉对准抓取。当前代码将抓取统一到 C++ 节点。下面单列改版后的运行记录，便于区分不同版本与演示方式。

| 功能 | 可核查的记录 |
|---|---|
| A2 键盘与停车 | 本地自动测试的[按键、指令、轮速与里程计](outputs/cpp_checks_20261227/keyboard/drive.csv)和[验收结果](outputs/cpp_checks_20261227/keyboard/result.json)。断发后约 0.48 秒左前轮速度绝对值首次低于 0.03 rad/s。 |
| A3、A4 固定抓取 | 标准 Gazebo 无界面运行的 [C++ 节点日志](outputs/cpp_checks_20261227/standard/task.log)，三次轨迹成功，抬升后密封保持有效。 |
| B1.2 视觉对准 | 标准 Gazebo 无界面运行的[任务日志](outputs/service_checks_20261227/standard_vision/task.log)和[逐次控制记录](outputs/service_checks_20261227/standard_vision/servo.csv)，指定工具块，连续六次判断达标后完成抓取。 |

## 环境和构建

使用 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、C++17、Python 3.12、OpenCV 4.6。以下命令从仓库根目录开始，在已安装 ROS 2、colcon 和 rosdep 的 Bash 终端中执行。首次使用 rosdep 的机器需先执行一次 `sudo rosdep init`。桌面演示需要图形环境和可用的本机 ROS 2 通信。

```bash
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths training_ws/src --ignore-src --rosdistro jazzy -y
source /opt/ros/jazzy/setup.bash
cd training_ws
colcon build
source install/local_setup.bash
ros2 pkg executables training_control
ros2 pkg executables training_vision
```

构建后应能看到 `pickup_cpp`、`keyboard_check` 和 `align.py`。后续每个新终端都从仓库根目录执行下面两行。所有终端使用相同的 `ROS_DOMAIN_ID`。使用 Zsh 时把两个后缀改成 `.zsh`。

```bash
source /opt/ros/jazzy/setup.bash
source training_ws/install/local_setup.bash
```

## 标准 Gazebo 演示

三个演示分别启动仿真，切换前用 Ctrl+C 关闭上一轮任务和仿真，等待进程退出。每次启动后在终端二执行 `ros2 control list_controllers`，等待 `joint_state_broadcaster`、`base`、`arm` 全部为 `active` 再操作。以下流程直接调用 ROS 2 命令。

### A2 · 官方键盘与超时停车

终端一启动入口场景。

```bash
ros2 launch training_control demo.launch.py sensors:=false
```

终端二启动官方键盘。

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p use_sim_time:=true -p speed:=0.22 -p turn:=1.2 \
  -r cmd_vel:=/base/cmd_vel
```

在键盘终端用 `i` 前进、逗号后退、`j` 左转、`l` 右转、`k` 停车。再按住 `i`，松开后保持键盘节点运行。控制器在最近一条指令超过 0.5 秒仿真时间后制动。分别在观察终端查看以下三个话题，按 Ctrl+C 结束当前观察。

```bash
ros2 topic echo /base/cmd_vel
ros2 topic echo /joint_states
ros2 topic echo /base/odom --field twist.twist
```

按 `k` 会收到零速指令。松开按键时指令停止更新，应看到四个车轮的实际角速度和里程计速度趋近零。轮速按 `name` 找到 `velocity` 中对应的下标。

### A3、A4 · 固定工位抓取

终端一使用题目提供的固定工位。

```bash
ros2 launch training_control demo.launch.py spawn:=pickup sensors:=false
```

终端三先观察密封状态。终端二在控制器激活后执行下面第二条命令。

```bash
# 终端三
ros2 topic echo /suction/sealed --qos-durability transient_local --qos-reliability reliable
# 终端二
ros2 run training_control pickup_cpp --ros-args -p use_sim_time:=true
```

依次观察接近、下探、开启吸盘、密封变为 true、抬升。核对三次 `Trajectory completed` 和最终 `Lift finished with seal active`，观察物资随吸盘离地。用 `ros2 topic echo /joint_states` 查看四轴位置，对照[模型关节限位](training_ws/src/training_description/urdf/platform.xacro#L82)。重做前重启固定工位。

### B1.2 · 默认场地识别与对准

终端一启用传感器，保持默认场地参数。启动文件同时启动负责机械臂的 C++ 服务。

```bash
ros2 launch training_control demo.launch.py sensors:=true
```

终端二选择工具块并执行对准。终端中可用 `ros2 service list` 确认 `/pickup/park` 与 `/pickup/grasp` 已上线。

```bash
ros2 run training_vision align.py --ros-args -p use_sim_time:=true \
  -p target:=tool -p grasp:=false -p save_dir:="$PWD/outputs/desktop"
```

节点先请求手臂移开，再根据轮组里程计驶出入口，利用彩色图检测、有效深度、相机内参和 TF 计算工具相对底盘的位置。前向目标 0.445 m，横向目标 0 m。两轴绝对误差均小于 0.014 m 时发送零速，连续六次有效判断达标后结束。检测画面发布到 `/vision/detections`，同时保存到 `outputs/desktop/camera/`，控制记录见 `outputs/desktop/servo.csv`。

如需演示对准后抓取，在新一轮默认场景里把 `grasp:=false` 改成 `grasp:=true`。整车闭环复测目标为工具块，其余三类有离线检测评估。

## B1.1 · 自主训练与评估

在题包的场地和贴图上随机改变相机距离、朝向和横向偏移。使用同一组位姿渲染图片并投影立方体的八个顶点，裁剪边界、过滤小框，将类别、归一化中心和宽高写入同名标注。场地真值用于离线标注和复核。在线对准使用传感器与里程计反馈。

模型从随机权重开始训练，使用三层卷积、单锚框 YOLOv2 Region 检测头和 Adam。训练 2,400 张、验证 400 张，batch 为 384 个窗口，初始学习率 0.0015。共 28 轮，第 25 轮验证损失最低，约为 0.4548。

| 材料 | 文件 |
|---|---|
| 训练配置、采集与训练源码 | [config.json](training_ws/src/training_vision/training/config.json) · [collect.py](training_ws/src/training_vision/training/collect.py) · [train.py](training_ws/src/training_vision/training/train.py) · [导出代码](training_ws/src/training_vision/training/darknet.py) |
| 训练记录 | [training.csv](outputs/training.csv) · [training.log](outputs/training.log) |
| 推理所需的三个配套文件 | [网络结构](training_ws/src/training_vision/model/cargo.cfg) · [Darknet 权重](training_ws/src/training_vision/model/cargo.weights) · [NumPy 参数与配置](training_ws/src/training_vision/model/cargo.npz) |
| 验证材料 | [评估代码](training_ws/src/training_vision/training/evaluate.py) · [逐框结果](outputs/predictions.csv) · [分项指标](outputs/metrics.json) · [四类样例](outputs/validation.jpg) |

验证置信度阈值为 0.95，NMS 阈值为 0.35。按同类且 IoU ≥ 0.5 一对一匹配，456 次预测中命中 425 个，真实标注共 447 个，精确率 93.20%，召回率 95.08%。训练与验证共用场地、材质和光照，换场景的效果仍需另测。

![食品、工具、仪器、药品的检测样例](outputs/validation.jpg)

### 可选复训

演示直接使用仓库中的模型。仓库保留采集源码与训练结果，未附 2,800 张原始图片。复训会重写权重、日志和评估结果，请在新副本里先完成全量构建。从仓库根目录执行以下命令，机器需支持 OGRE2 渲染。先确认训练和验证图片生成完整，再执行训练和评估。

```bash
source /opt/ros/jazzy/setup.bash
source training_ws/install/local_setup.bash
xacro training_ws/src/training_control/urdf/controlled.xacro sensors:=true > outputs/robot.urdf
gz sdf -p outputs/robot.urdf > outputs/robot.sdf
python3 offline/prepare.py
python3 training_ws/src/training_vision/training/collect.py
```

确认 `outputs/data/train` 有 2,400 张图片且 `outputs/data/val` 有 400 张图片，各有同名标签。缺少验证数据时直接执行评估会覆盖原指标。

```bash
set -o pipefail
python3 training_ws/src/training_vision/training/train.py | tee outputs/training.log
python3 training_ws/src/training_vision/training/evaluate.py
cd training_ws
colcon build --packages-select training_vision
```

## 功能包和资源

| 包 | 职责 |
|---|---|
| [training_sim](training_ws/src/training_sim/) | 题包场地生成、四类贴图、吸盘物理插件 |
| [training_description](training_ws/src/training_description/) | 四轮平台、四轴机械臂、吸盘和传感器模型 |
| [training_bringup](training_ws/src/training_bringup/) | Gazebo 场地、机器人生成、ROS 桥接 |
| [training_control](training_ws/src/training_control/) | ros2_control 接口、控制器参数、标准启动、C++ 抓取及键盘自测 |
| [training_vision](training_ws/src/training_vision/) | 采集标注、检测器训练和评估、RGB-D 定位与底盘闭环 |
| [training_local](training_ws/src/training_local/) | 进程内仿真、关节接口、相机及训练数据渲染器 |

工程从发放的 `training_ws` 扩展，保留[原始说明](training_ws/原始说明.md)、[许可证](training_ws/LICENSE)和[模型来源说明](training_ws/NOTICE)。采用 ROS 2、Gazebo、gz_ros2_control、diff_drive_controller、joint_trajectory_controller、joint_state_broadcaster、teleop_twist_keyboard、TF2、OpenCV DNN、NumPy、SciPy、Eigen 与 Darknet 文件布局。附带的本地自动测试和可视化工具使用 Pillow、Matplotlib、PyQt5 和 Noto CJK 字体，保留在 `offline/` 与 `run.sh`，标准演示无需调用项目 Shell 脚本。

使用 OpenAI Codex 辅助编写和调试控制与视觉代码、数据采集及训练程序、验证脚本，分析日志并整理视频和文档。个人已在本机运行原版构建、键盘、固定抓取和视觉流程。
