#pragma once
#include <gz/rendering.hh>
#include <sdf/World.hh>
#include <sdf/Model.hh>
#include <sdf/Link.hh>
#include <sdf/Visual.hh>
#include <sdf/Geometry.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Plane.hh>
#include <sdf/Material.hh>
#include <sdf/Pbr.hh>
#include <map>
#include <string>

namespace local {
namespace gr = gz::rendering;
using gz::math::Pose3d;
using gz::math::Vector3d;

class Scene {
  gr::ScenePtr scene;
  std::string labels;
  gr::VisualPtr addShape(const sdf::Visual &shape) {
    auto geometry = shape.Geom();
    auto visual = scene->CreateVisual();
    Vector3d scale;
    if (auto box = geometry->BoxShape()) {
      scale = box->Size();
      visual->AddGeometry(scene->CreateBox());
    } else if (auto cylinder = geometry->CylinderShape()) {
      scale.Set(2*cylinder->Radius(), 2*cylinder->Radius(), cylinder->Length());
      visual->AddGeometry(scene->CreateCylinder());
    } else if (auto plane = geometry->PlaneShape()) {
      scale.Set(plane->Size().X(), plane->Size().Y(), 1.);
      visual->AddGeometry(scene->CreatePlane());
    } else {
      throw std::runtime_error("Unsupported geometry: " + shape.Name());
    }
    visual->SetLocalScale(scale);
    visual->SetLocalPose(shape.RawPose());
    auto material = scene->CreateMaterial();
    if (auto m = shape.Material()) {
      material->SetDiffuse(m->Diffuse());
      material->SetAmbient(m->Ambient());
      material->SetSpecular(m->Specular());
      if (auto pbr=m->PbrMaterial()) {
        auto map=pbr->Workflow(sdf::PbrWorkflowType::METAL)->AlbedoMap();
        material->SetTexture(labels + map.substr(map.rfind('/')));
        material->SetMetalness(0.);
        material->SetRoughness(.9);
      }
    }
    visual->SetMaterial(material);
    return visual;
  }
public:
  std::map<std::string,gr::VisualPtr> links;
  explicit Scene(const sdf::World &world, const std::string &path) : labels(path) {
    auto engine=gr::engine("ogre2", {{"headless", "1"}});
    if (!engine) throw std::runtime_error("OGRE2 unavailable");
    scene=engine->CreateScene("training_room");
    scene->SetAmbientLight(.62,.62,.62);
    scene->SetBackgroundColor(.23,.26,.31);
    auto light=scene->CreateDirectionalLight();
    light->SetDirection(-.2,.35,-1);
    light->SetDiffuseColor(.85,.85,.85);
    light->SetCastShadows(false);
    scene->RootVisual()->AddChild(light);
    for(size_t i=0;i<world.ModelCount();++i) {
      auto model=world.ModelByIndex(i);
      for(size_t j=0;j<model->LinkCount();++j) {
        auto link=model->LinkByIndex(j);
        auto group=scene->CreateVisual();
        group->SetLocalPose(model->RawPose()*link->RawPose());
        for(size_t k=0;k<link->VisualCount();++k)
          group->AddChild(addShape(*link->VisualByIndex(k)));
        scene->RootVisual()->AddChild(group);
        links[model->Name()+"/"+link->Name()]=group;
      }
    }
  }
  gr::CameraPtr camera(bool depth=false) {
    gr::CameraPtr cam;
    if (depth) cam=scene->CreateDepthCamera();
    else cam=scene->CreateCamera();
    cam->SetImageWidth(640);
    cam->SetImageHeight(360);
    cam->SetAspectRatio(640./360.);
    cam->SetHFOV(1.2);
    cam->SetNearClipPlane(.2);
    cam->SetFarClipPlane(5);
    scene->RootVisual()->AddChild(cam);
    return cam;
  }
};
}
