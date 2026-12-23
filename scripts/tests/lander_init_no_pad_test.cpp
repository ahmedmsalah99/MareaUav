// Offline test of Lander INIT without a pad frame (no ROS). Build: see the PR description.
#include "guidance_system/autom/Lander/Lander.h"
#include <cstdio>
// Scenario: INIT starts with the drone at the move point, BEFORE any AprilTag frame.
static MavState drone(double x,double y,double z){ MavState s; s.setPosition(x,y,z); s.setYaw(3.14); s.IsValid=true; return s; }
static void tick(Lander& L,const char* tag,int n){
  for(int i=0;i<n;i++){ L.run(); }
  MavState c=L.getCommand(); printf("%-34s target (%+.2f, %+.2f, %.2f)\n",tag,c.getX(),c.getY(),c.getZ());
}
int main(){
  Lander L; L.initStateMachine();
  MavState noSonar; noSonar.IsValid=false; L.setUltrasonicInfo(noSonar);
  L.setState(drone(0,-0.4,1.8));
  MavState noVision; noVision.IsValid=false; noVision.VisionDataUpdated=false; L.setVisionPose(noVision);
  tick(L,"1) no pad frame yet:",5);
  // A real detection: pad at (0,-1.4,0.05) -> offset drone->pad (0,-1.0,-1.75)
  MavState v; v.setPosition(0,-1.0,-1.75); v.IsValid=true; v.VisionDataUpdated=true; v.visionFrameStampUs=1;
  L.setVisionPose(v);
  tick(L,"2) after first pad frame:",5);
  printf("   expected with pad (0,-1.4,0.05): z = 0.05+1.6 = 1.65\n");
  L.setState(drone(0.3,-0.2,2.2));
  MavState stale=v; stale.VisionDataUpdated=false; L.setVisionPose(stale);
  tick(L,"3) pad lost, drone moved:",5);
  L.initStateMachine(); L.setVisionPose(stale);
  tick(L,"4) re-INIT, no pad in view:",5);
}
