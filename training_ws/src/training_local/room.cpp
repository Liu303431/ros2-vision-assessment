#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/SystemLoader.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/Model.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>
#include <sdf/Model.hh>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <thread>
#include <csignal>
#include <controller_manager/controller_manager.hpp>
namespace training_local { void connect(gz::sim::EntityComponentManager &, gz::sim::Entity); }
#include <fstream>
namespace local {
std::function<void(int)> setup(const sdf::World &, gz::sim::Entity,
    gz::sim::EntityComponentManager &, rclcpp::Node::SharedPtr, const std::string &);
}
using namespace gz::sim;
using namespace std::chrono_literals;
static volatile std::sig_atomic_t stopped = 0;
int main(int argc, char** argv) {
  if (argc!=5 || !std::getenv("SIM_OUTPUT")) {
    std::cerr << "Use offline/test_room.sh to supply the world, URDF, controls and labels.\n";
    return 2;
  }
  sdf::Root root;
  for (const auto &error : root.Load(argv[1])) std::cerr << error << std::endl;
  EntityComponentManager ecm;
  EventManager events;
  SdfEntityCreator creator(ecm,events);
  auto world = root.WorldByIndex(0);
  if (!world) return 2;
  auto id = creator.CreateEntities(world);
  Entity robot = World(id).ModelByName(ecm,"training_robot");
  SystemLoader loader;
  std::vector<SystemPluginPtr> systems;
  auto load = [&](Entity host, const sdf::Plugin& plugin) {
    std::cerr << "Loading " << plugin.Name() << std::endl;
    auto instance = loader.LoadPlugin(plugin).value();
    if (auto config = instance->QueryInterface<ISystemConfigure>())
      config->Configure(host,plugin.ToElement(),ecm,events);
    systems.push_back(instance);
  };
  load(id,world->Plugins()[0]);
  for(const auto &plugin:world->ModelByName("training_robot")->Plugins())
    if (plugin.Name()=="training_sim::SuctionSystem") load(robot,plugin);
  if (!rclcpp::ok()) rclcpp::init(0,nullptr);
  auto node=std::make_shared<rclcpp::Node>("local_gazebo");
  auto clock=node->create_publisher<rosgraph_msgs::msg::Clock>("/clock",10);
  training_local::connect(ecm, robot);
  auto executor=std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(),3);
  auto options=controller_manager::get_cm_node_options();
  options.arguments({"--ros-args","--params-file",argv[3]});
  std::ifstream file(argv[2]);
  std::string urdf((std::istreambuf_iterator<char>(file)), {});
  auto cm=std::make_shared<controller_manager::ControllerManager>(
      executor,urdf,true,"controller_manager","",options);
  executor->add_node(cm);
  std::thread spinner([&]{ executor->spin(); });
  auto capture=local::setup(*world,id,ecm,node,argv[4]);
  std::signal(SIGINT, [](int){stopped = 1;});
  auto start=std::chrono::steady_clock::now();
  auto tool=World(id).ModelByName(ecm,"cargo_1");
  auto tip=Model(robot).LinkByName(ecm,"suction_tip");
  std::ofstream data(std::string(getenv("SIM_OUTPUT"))+"/truth.csv");
  data<<"time,x,y,yaw,tip_x,tip_y,tip_z,tool_x,tool_y,tool_z"<<std::endl;
  UpdateInfo step{};
  step.paused=false;
  step.dt=2ms;
  for(int i=0;i<60000 && !stopped && rclcpp::ok();i++) {
    step.simTime+=step.dt;
    step.iterations++;
    if(i%5==0) {
      rosgraph_msgs::msg::Clock msg;
      msg.clock=rclcpp::Time(step.simTime.count());
      clock->publish(msg);
      rclcpp::Time now(msg.clock);
      const rclcpp::Duration dt=10ms;
      cm->read(now,dt);
      cm->update(now,dt);
    }
    // The Gazebo physics system consumes velocity commands every physics step.
    cm->write(rclcpp::Time(step.simTime.count(), RCL_ROS_TIME), 2ms);
    for(auto& sys:systems)
      if(auto p=sys->QueryInterface<ISystemPreUpdate>()) p->PreUpdate(step,ecm);
    for(auto& sys:systems)
      if(auto p=sys->QueryInterface<ISystemUpdate>()) p->Update(step,ecm);
    for(auto& sys:systems)
      if(auto p=sys->QueryInterface<ISystemPostUpdate>()) p->PostUpdate(step,ecm);
    ecm.ClearNewlyCreatedEntities();
    ecm.SetAllComponentsUnchanged();
    ecm.ProcessRemoveEntityRequests();
    if(i%10==0) {
      auto base=worldPose(robot,ecm);
      data<<step.simTime.count()*1e-9<<","<<base.X()<<","<<base.Y()<<","<<base.Yaw();
      for(auto e:{tip,tool}) {
        auto pose=worldPose(e,ecm);
        data<<","<<pose.X()<<","<<pose.Y()<<","<<pose.Z();
      }
      data<<std::endl;
    }
    if(i%35==0) capture((i+1)*2);
    std::this_thread::sleep_until(start+step.simTime);
  }
  executor->cancel();
  spinner.join();
  executor->remove_node(cm);
  cm.reset();
  rclcpp::shutdown();
}
