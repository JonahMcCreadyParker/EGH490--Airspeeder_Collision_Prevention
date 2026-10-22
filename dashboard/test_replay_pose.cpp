#include "replay_pose.hpp"
#include <cassert>
#include <limits>
int main() {
  using namespace airspeeder;
  std::vector<RecordedPose> rows{{1,0,2,3,3.1},{1.1,10,4,5,3.2},{2,50,6,7,3.3}};
  RecordedPose p;
  assert(samplePose(rows,1.05,.15,p));
  assert(std::abs(p.x-5)<1e-9&&std::abs(p.z-4)<1e-9);
  assert(std::abs(p.yaw-3.15)<1e-9);
  assert(!samplePose(rows,1.5,.15,p)); // Do not invent motion through telemetry gaps.
  assert(!samplePose(rows,.9,.15,p));
  assert(samplePose(rows,2,.15,p)&&p.x==50);
  ReplayTimeline t(10,20);
  t.advance(2);assert(t.time==12);
  t.paused=true;t.advance(5);assert(t.time==12);
  t.seek(15);assert(t.time==15&&t.paused);
  t.seek(std::numeric_limits<double>::quiet_NaN());assert(t.time==15);
  t.restart();assert(t.time==10&&!t.paused);
  t.advance(50);assert(t.time==20&&t.paused);
  t.seek(5);assert(t.time==10);
}
