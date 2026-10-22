// Camera-only instrumentation: no writes to aircraft dynamics or control.
#include <array>
#include <cmath>
#include <string>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <sdf/Root.hh>

namespace airspeeder {
class DashboardCameras : public gz::sim::System,
                         public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPreUpdate {
  std::array<gz::sim::Entity,3> cameras{};
public:
  void Configure(const gz::sim::Entity &world,
                 const std::shared_ptr<const sdf::Element> &settings,
                 gz::sim::EntityComponentManager &ecm,
                 gz::sim::EventManager &events) override {
    gz::sim::SdfEntityCreator creator(ecm,events);
    const auto width=settings->Get<unsigned int>("image_width",640u).first;
    const auto height=settings->Get<unsigned int>("image_height",360u).first;
    const auto rate=settings->Get<double>("update_rate",30.).first;
    const std::array<std::string,3> names{"vehicle_1","vehicle_2","external"};
    for (int i=0;i<3;++i) {
      const std::string xml =
        "<sdf version='1.9'><model name='dashboard_camera_"+names[i]+"'>"
        "<static>true</static><pose>0 0 30 0 0 0</pose><link name='camera_link'>"
        "<sensor name='camera' type='camera'><always_on>true</always_on>"
        "<update_rate>"+std::to_string(rate)+"</update_rate><topic>/airspeeder/camera/"+names[i]+"/image</topic>"
        "<camera><horizontal_fov>1.3962634</horizontal_fov>"
        "<image><width>"+std::to_string(width)+"</width><height>"+std::to_string(height)+
        "</height><format>R8G8B8</format></image>"
        "<clip><near>0.08</near><far>2500</far></clip></camera>"
        "</sensor></link></model></sdf>";
      sdf::Root root;
      if (!root.LoadSdfString(xml).empty() || !root.Model()) continue;
      cameras[i]=creator.CreateEntities(root.Model());
      creator.SetParent(cameras[i],world);
    }
  }
  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    for (int i=0;i<3;++i) {
      auto target=ecm.EntityByComponents(gz::sim::components::Model(),
        gz::sim::components::Name(i==1?"x500_1":"x500_0"));
      if (!target || !cameras[i]) continue;
      auto pose=gz::sim::worldPose(target,ecm);
      gz::math::Pose3d camera;
      if (i<2) {
        camera=pose*gz::math::Pose3d(0.45,0,0.15,0,0,0);
      } else {
        camera.Pos()=pose.Pos()+gz::math::Vector3d(-4.46,-4.46,6.);
        camera.Rot()=gz::math::Quaterniond(0,std::atan2(6.,std::hypot(4.46,4.46)),
                                         std::atan2(4.46,4.46));
      }
      ecm.SetComponentData<gz::sim::components::Pose>(cameras[i],camera);
      ecm.SetChanged(cameras[i],gz::sim::components::Pose::typeId,
                     gz::sim::ComponentState::PeriodicChange);
    }
  }
};
}
GZ_ADD_PLUGIN(airspeeder::DashboardCameras,gz::sim::System,
              airspeeder::DashboardCameras::ISystemConfigure,
              airspeeder::DashboardCameras::ISystemPreUpdate)
