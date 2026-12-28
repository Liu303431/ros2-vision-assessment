#include "scene.hpp"
#include <sdf/Root.hh>
#include <iostream>
#include <fstream>

int main(int argc, char** argv) {
  if (argc!=5) return 2;
  sdf::Root root;
  for(auto &error:root.Load(argv[1])) std::cerr<<error<<std::endl;
  local::Scene scene(*root.WorldByIndex(0),argv[2]);
  auto camera=scene.camera();
  auto image=camera->CreateImage();
  std::ifstream input(argv[3]);
  double x,y,yaw;
  std::string name;
  while(input>>name>>x>>y>>yaw) {
    camera->SetLocalPose({x,y,.53,0,.75,yaw});
    camera->Capture(image);
    std::ofstream file(std::string(argv[4])+"/"+name+".ppm", std::ios::binary);
    file<<"P6\n640 360\n255\n";
    file.write(image.Data<char>(),640*360*3);
  }
}
