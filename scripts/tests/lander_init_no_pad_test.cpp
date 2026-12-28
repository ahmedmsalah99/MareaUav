// Offline test of the yaw Lander commands in INIT (no ROS). Run with M2M_MODE=1
// (mocap, INIT_FACE_PAD=1). Yaws are PX4 headings in degrees. Build: see the PR.
#include "guidance_system/autom/Lander/Lander.h"
#include <cstdio>
static double rad(double d){ return d*M_PI/180; }
static MavState drone(double yawDeg){
  MavState s; s.setPosition(0,-0.4,1.8);
  s.setOrientation(Eigen::Quaterniond(cos(rad(yawDeg)/2),0,0,sin(rad(yawDeg)/2))); s.IsValid=true; return s;
}
// A detection whose pad heading is padDeg (PAD_EST_YAW_OFFSET_RAD = 1.57 is added by the Lander).
static MavState pad(double padDeg,long stamp){
  MavState v; v.setPosition(0,-1.0,-1.75); double a=rad(padDeg)-1.57;
  v.setOrientation(Eigen::Quaterniond(cos(a/2),0,0,sin(a/2)));
  v.IsValid=true; v.VisionDataUpdated=true; v.visionFrameStampUs=stamp; return v;
}
static void tick(Lander& L,const char* tag,int n){
  for(int i=0;i<n;i++) L.run();
  MavState c=L.getCommand();   // commanded yaw is -(PX4 yaw)
  printf("%-44s commanded yaw %+5.0f  z %.2f\n",tag,-c.getYaw()*180/M_PI,c.getZ());
}
int main(){
  Lander L; L.initStateMachine();
  MavState noSonar; noSonar.IsValid=false; L.setUltrasonicInfo(noSonar);
  MavState none; none.IsValid=false; none.VisionDataUpdated=false;
  // Land.hpp sets the heading the landing started with (176) before every run().
  L.setYaw(-rad(176)); L.setState(drone(176)); L.setVisionPose(none);
  tick(L,"1) no pad, drone at 176:",3);
  L.setState(drone(150)); tick(L,"2) no pad, drone now at 150:",3);
  L.setVisionPose(pad(0,1)); tick(L,"3) first pad frame, pad 0:",1);
  tick(L,"   0.1 s later:",5);
  MavState lost=pad(0,1); lost.VisionDataUpdated=false;
  L.setState(drone(120)); L.setVisionPose(lost); tick(L,"4) pad lost, drone at 120:",3);
  L.setVisionPose(pad(60,2)); tick(L,"5) pad back with a new heading, 60:",1);
}
