// Recorded poses only. No forces, PX4 messages, dynamics, or control algorithms.
#include "replay_pose.hpp"
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/stringmsg.pb.h>

namespace airspeeder {
class DashboardReplay : public gz::sim::System,public gz::sim::ISystemConfigure,
                        public gz::sim::ISystemPreUpdate {
  std::array<std::vector<RecordedPose>,2> rows;
  std::unique_ptr<ReplayTimeline> timeline;
  double maxGap=.15,lastState=-1;
  uint64_t generation=0;
  gz::transport::Node transport;
  gz::transport::Node::Publisher clockPub,statePub;
  std::mutex mutex;
  std::vector<std::string> commands;
public:
  void Configure(const gz::sim::Entity &,const std::shared_ptr<const sdf::Element> &s,
                 gz::sim::EntityComponentManager &,gz::sim::EventManager &) override {
    double start=s->Get<double>("start"),end=s->Get<double>("end");
    maxGap=s->Get<double>("max_gap");
    timeline=std::make_unique<ReplayTimeline>(start,end);
    for(int i=0;i<2;++i) {
      std::ifstream stream(s->Get<std::string>("poses_"+std::to_string(i+1)));
      if(!stream)throw std::runtime_error("Cannot read recorded render poses");
      std::string line;std::getline(stream,line);
      while(std::getline(stream,line)) {
        std::replace(line.begin(),line.end(),',',' ');
        RecordedPose p;std::istringstream values(line);
        if(!(values>>p.t>>p.x>>p.y>>p.z>>p.yaw)
           ||!std::isfinite(p.t)||!std::isfinite(p.x)||!std::isfinite(p.y)
           ||!std::isfinite(p.z)||!std::isfinite(p.yaw)
           ||(!rows[i].empty()&&p.t<=rows[i].back().t))
          throw std::runtime_error("Invalid recorded render poses");
        rows[i].push_back(p);
      }
      if(rows[i].size()<2||rows[i].front().t>start||rows[i].back().t<end)
        throw std::runtime_error("Render poses do not cover replay interval");
    }
    clockPub=transport.Advertise<gz::msgs::Clock>("/airspeeder/replay/clock");
    statePub=transport.Advertise<gz::msgs::StringMsg>("/airspeeder/replay/state");
    transport.Subscribe("/airspeeder/replay/command",
      &DashboardReplay::Command,this);
  }
  void Command(const gz::msgs::StringMsg &msg) {
    std::lock_guard<std::mutex> lock(mutex);
    if(commands.size()<100)commands.push_back(msg.data());
  }
  void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm) override {
    if(!timeline)return;
    timeline->advance(std::chrono::duration<double>(info.dt).count());
    {
      std::lock_guard<std::mutex> lock(mutex);
      for(const auto &cmd:commands) {
        if(cmd=="pause")timeline->paused=true;
        else if(cmd=="play")timeline->paused=false;
        else if(cmd=="restart"){timeline->restart();++generation;}
        else if(cmd.rfind("seek:",0)==0) {
          try {size_t n;double t=std::stod(cmd.substr(5),&n);
            if(n==cmd.size()-5&&std::isfinite(t)){timeline->seek(t);++generation;}
          }catch(const std::exception &) {}
        }
      }
      commands.clear();
    }
    bool valid=true;
    for(int i=0;i<2;++i) {
      RecordedPose p;
      auto target=ecm.EntityByComponents(gz::sim::components::Model(),
                      gz::sim::components::Name("x500_"+std::to_string(i)));
      if(!target||!samplePose(rows[i],timeline->time,maxGap,p)){valid=false;continue;}
      ecm.SetComponentData<gz::sim::components::Pose>(target,
        gz::math::Pose3d(p.x,p.y,p.z,0,0,p.yaw));
      ecm.SetChanged(target,gz::sim::components::Pose::typeId,gz::sim::ComponentState::PeriodicChange);
    }
    gz::msgs::Clock clock;
    auto ns=static_cast<int64_t>(std::llround(timeline->time*1e9));
    clock.mutable_sim()->set_sec(ns/1000000000);
    clock.mutable_sim()->set_nsec(ns%1000000000);
    clockPub.Publish(clock);
    double world=std::chrono::duration<double>(info.simTime).count();
    if(world-lastState>=.1||lastState<0) {
      std::ostringstream json;
      json<<std::setprecision(12)<<"{\"start_s\":"<<timeline->start<<",\"end_s\":"<<timeline->end
          <<",\"time_s\":"<<timeline->time<<",\"world_time_s\":"<<world
          <<",\"paused\":"<<(timeline->paused?"true":"false")
          <<",\"generation\":"<<generation
          <<",\"valid\":"<<(valid?"true":"false")<<"}";
      gz::msgs::StringMsg msg;msg.set_data(json.str());statePub.Publish(msg);
      lastState=world;
    }
  }
};
}
GZ_ADD_PLUGIN(airspeeder::DashboardReplay,gz::sim::System,
              airspeeder::DashboardReplay::ISystemConfigure,airspeeder::DashboardReplay::ISystemPreUpdate)
