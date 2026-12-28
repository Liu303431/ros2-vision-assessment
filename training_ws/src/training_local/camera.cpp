#include "scene.hpp"
#include <gz/sim/World.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace local {
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using gz::sim::Entity;
using gz::sim::EntityComponentManager;

class Rig {
  Scene scene;
  std::map<Entity,gr::VisualPtr> moving;
  Entity mount,base;
  gr::CameraPtr camera,external;
  gr::DepthCameraPtr depth;
  gz::common::ConnectionPtr connection;
  rclcpp::Publisher<Image>::SharedPtr rgbPub,depthPub;
  rclcpp::Publisher<Info>::SharedPtr infoPub;
  Info info;
  Image rgb,range;
  std::string folder;
public:
  Rig(const sdf::World &world, Entity id, EntityComponentManager &ecm,
      rclcpp::Node::SharedPtr node, const std::string &labels)
    : scene(world,labels), folder(getenv("SIM_OUTPUT")) {
    for(auto &[key,visual]:scene.links) {
      auto sep=key.find('/');
      auto name=key.substr(0,sep);
      if(world.ModelByName(name)->Static()) continue;
      gz::sim::Model model(gz::sim::World(id).ModelByName(ecm,name));
      auto link=model.LinkByName(ecm,key.substr(sep+1));
      if(!link) throw std::runtime_error(key);
      moving[link]=visual;
      if(key=="training_robot/camera_link") mount=link;
      if(key=="training_robot/base_footprint") base=link;
    }
    camera=scene.camera();
    depth=std::dynamic_pointer_cast<gr::DepthCamera>(scene.camera(true));
    external=scene.camera();
    external->SetNearClipPlane(.05);
    rgbPub=node->create_publisher<Image>("/training/camera/image",2);
    depthPub=node->create_publisher<Image>("/training/camera/depth_image",2);
    infoPub=node->create_publisher<Info>("/training/camera/camera_info",2);
    info.width=rgb.width=range.width=640;
    info.height=rgb.height=range.height=360;
    rgb.encoding="rgb8";
    range.encoding="32FC1";
    rgb.step=640*3;
    range.step=640*4;
    range.data.resize(range.step*360);
    double f=320/std::tan(.6);
    info.k={f,0,320,0,f,180,0,0,1};
    info.p={f,0,320,0,0,f,180,0,0,0,1,0};
    info.header.frame_id="camera_optical_frame";
    connection=depth->ConnectNewDepthFrame([&](const float *pixels,unsigned int w,
        unsigned int h,unsigned int,const std::string &){
      std::memcpy(range.data.data(),pixels,w*h*sizeof(float));
    });
  }

  void capture(EntityComponentManager &ecm, int ms) {
    for(auto &[entity,visual]:moving) visual->SetLocalPose(gz::sim::worldPose(entity,ecm));
    auto pose=gz::sim::worldPose(mount,ecm);
    camera->SetLocalPose(pose);
    depth->SetLocalPose(pose);
    auto frame=camera->CreateImage();
    camera->Capture(frame);
    depth->Update();
    info.header.stamp=rclcpp::Time(int64_t(ms)*1000000);
    rgb.header=range.header=info.header;
    auto pixels=frame.Data<unsigned char>();
    rgb.data.assign(pixels,pixels+rgb.step*360);
    infoPub->publish(info);
    depthPub->publish(range);
    rgbPub->publish(rgb);
    auto robot=gz::sim::worldPose(base,ecm);
    if (robot.X()<.24) {
      // Look over the entry wall. A fixed frame also makes wheel travel visible.
      external->SetLocalPose({-.13,-.55,1.55,0,1.16,1.57});
    } else {
      external->SetLocalPose({robot.X()+.55,robot.Y()-1.14,.85,0,.50,1.79});
    }
    external->Capture(frame);
    cv::Mat bgr;
    cv::cvtColor(cv::Mat(360,640,CV_8UC3,frame.Data()),bgr,cv::COLOR_RGB2BGR);
    cv::imwrite(folder+"/frames/"+std::to_string(ms)+".jpg",bgr);
  }
};

std::function<void(int)> setup(const sdf::World &world, Entity id,
    EntityComponentManager &ecm, rclcpp::Node::SharedPtr node, const std::string &labels) {
  auto rig=std::make_shared<Rig>(world,id,ecm,node,labels);
  return [rig,&ecm](int ms){rig->capture(ecm,ms);};
}
}
