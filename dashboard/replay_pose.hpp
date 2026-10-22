#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace airspeeder {
struct RecordedPose {double t,x,y,z,yaw;};
inline bool samplePose(const std::vector<RecordedPose> &rows,double t,double maxGap,RecordedPose &out) {
  if(rows.empty()||t<rows.front().t||t>rows.back().t)return false;
  auto next=std::lower_bound(rows.begin(),rows.end(),t,
                            [](const RecordedPose &p,double v){return p.t<v;});
  if(next!=rows.end()&&next->t==t){out=*next;return true;}
  if(next==rows.begin()||next==rows.end())return false;
  auto prev=next-1;
  if(next->t-prev->t>maxGap)return false;
  double a=(t-prev->t)/(next->t-prev->t);
  out={t,prev->x+a*(next->x-prev->x),prev->y+a*(next->y-prev->y),
         prev->z+a*(next->z-prev->z),prev->yaw+a*(next->yaw-prev->yaw)};
  return true;
}
struct ReplayTimeline {
  double start,end,time;
  bool paused=false;
  ReplayTimeline(double first,double last):start(first),end(last),time(first) {
    if(!std::isfinite(first)||!std::isfinite(last)||last<=first)
      throw std::invalid_argument("Invalid replay interval");
  }
  void advance(double dt) {
    if(!paused&&dt>0)time=std::min(end,time+dt);
    if(time>=end)paused=true;
  }
  void seek(double t) {if(std::isfinite(t))time=std::clamp(t,start,end);}
  void restart(){time=start;paused=false;}
};
}
