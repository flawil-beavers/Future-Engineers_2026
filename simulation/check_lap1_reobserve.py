"""Execute actual lap1 recovery states across soft drift and hard faults.

Motion geometry is controlled here; existing swept-geometry checks remain
separate. This verifies dispatch, braking, fresh frames and safe-resume gates.
"""
import subprocess
import shutil
from check_connector_servo_resume import ROOT, block


def main():
    path=(ROOT/'src/obstacle_path.cpp').read_text()
    source=r'''
#include <cmath>
#include <cstdint>
#include <iostream>
#include <cassert>
#include <algorithm>
constexpr int A0=0,A1=1,A2=2;
using std::isfinite;
constexpr float PI=3.14159265358979323846f;
#include "drive_profile.h"
constexpr int COURSE_SEATS_PER_STATION=2;
struct PositionEstimate{float x_mm=0,y_mm=0,heading_deg=0;};
struct DiscoveryStation{uint8_t clearFrames[2]={};bool seatObservedClear[2]={};};
DiscoveryStation discoveryStations[12];
struct ViewSeat{float headingDeg=0;} seats[24];
int routeTurnSign=1;
''' + path[path.index('enum CornerViewPhase :'):path.index('PathPoint\nfindLookahead',path.index('enum CornerViewPhase :'))] + r'''
uint32_t now=1000;float encoder=0;PositionEstimate pose;
float measured_speed=0;
bool lapCountingArmed=false,viewHasNoSign=false;
uint16_t discoveryAssumedEmptyMask=0;
struct PathPoint{float distanceMm=0;}baselinePath[9];
int speed=0,steering=0,collected=0,preflights=0,resumes=0;
bool locked=false,resolved=false,resumeSafe=false,arcSafe=false,commandSafe=true;
float maximumArcCheck=INFINITY;
float lastArcTravel=0;
int onlySafeArcSteering=999;
bool closerViewAvailable=false;
float viewBeforeRange=530,viewAfterRange=365;
bool servo_disabled=true,discoveryHolding=true,discoveryBlocked=false;
int discoveryHoldStation=3,discoveryBlockedStation=-1,progressIndex=0;
uint32_t discoveryHoldStartMs=0,lastDiscoveryNudgeUpdateMs=0;
float lastDiscoveryTargetNudgeDeg=0;
struct Log{template<class T>void print(T){}template<class T>void println(T){}
 template<class T>void print(T,int){}template<class T>void println(T,int){}}Serial;
uint32_t millis(){return now;}uint32_t micros(){return now*1000;}
float get_distance(){return encoder;}PositionEstimate get_position_struct(){return pose;}
float wrap180(float a){while(a>180)a-=360;while(a<-180)a+=360;return a;}
void holdCornerViewCentered(){speed=0;steering=0;}
void holdCornerViewSteering(int s){speed=0;steering=s;}
void set_steering(int s){steering=s;}void set_speed(int s){speed=s;}
void lockCornerView(const char*){locked=true;speed=0;cornerViewPhase=CORNER_VIEW_LOCKED;}
void logCornerViewPose(const char*,const PositionEstimate&,float){}
bool stationDirectlyResolved(uint8_t){return resolved;}
bool cornerViewNoSignInFrame(const PositionEstimate&){return viewHasNoSign;}
void activateCwStoredSeat(float){}
void activateCcwStoredSeats(float){}
bool discoveryResumeFromViewSafe(const PositionEstimate&,uint16_t&i){++resumes;i=8;return resumeSafe;}
void collectCornerViewFrame(const PositionEstimate&,bool fresh){if(fresh){++collected;++cornerViewStoppedFrames;}}
int getLargestObstacle(){return 0;}float cornerViewMinimumRange(int){return 220;}
bool obstacle_blob_valid_for_acquisition(int){return false;}
float cornerViewReverseDistance(const PositionEstimate&,uint8_t,float){return 0;}
bool cornerViewSweepSafe(const PositionEstimate&,float){return false;}
int cornerViewStraightSteering(const PositionEstimate&,int){return 0;}
bool cornerViewSteeredCommandSafe(const PositionEstimate&,int,int,int=15){++preflights;return commandSafe;}
PositionEstimate cornerViewArcPose(PositionEstimate p,int,float travel){
 if(closerViewAvailable&&travel>0)p.x_mm+=travel;
 return p;
}
bool cornerViewArcSafe(const PositionEstimate&,int candidate,float distance){
 ++preflights;lastArcTravel=distance;
 return arcSafe&&fabsf(distance)<=maximumArcCheck&&
  (onlySafeArcSteering==999||onlySafeArcSteering==candidate);
}
bool beginCornerViewExtra(const PositionEstimate&){++preflights;return false;}
void seatCameraGeometry(uint8_t,const PositionEstimate &view,float &bearing,float &range){
 bearing=2;range=!closerViewAvailable ? 365.f : view.x_mm<=0 ? viewBeforeRange : viewAfterRange;
}
bool seatComfortablyVisible(uint8_t seat,const PositionEstimate &view){
 float bearing,range;seatCameraGeometry(seat,view,bearing,range);
 return range>=OBSTACLE_DISCOVERY_VIEW_MIN_MM && range<=OBSTACLE_DISCOVERY_VIEW_MAX_MM;
}
''' + block(path,path.index('bool beginCornerViewExtra(')).replace('beginCornerViewExtra','chooseExtraView')+'\n' + block(path,path.index('void reobserveCornerView('))+'\n' + block(path,path.index('bool resumeDiscoveryFromView('))+'\n' + block(path,path.index('bool resumeAfterEmptySearch('))+'\n' + block(path,path.index('void updateCornerViewExtra('))+'\n' + block(path,path.index('void updateCornerView(bool'))+'\n' + path[path.index('void obstacle_path_sensor_hold()'):path.index('void obstacle_path_reset()')]+r'''
void reset(){
 pose={};encoder=0;cornerViewOrigin={};cornerViewOriginEncoder=cornerViewProgressEncoder=0;
 cornerViewStation=3;cornerViewPhase=CORNER_VIEW_REVERSE;cornerViewPhaseMs=now;
 cornerViewSearchStartMs=cornerViewLastFallbackMs=now;
 viewHasNoSign=false;discoveryAssumedEmptyMask=0;
 cornerViewDistanceMm=90;cornerViewMeasuredReverseMm=0;
 cornerViewSensorPaused=cornerViewGentleReverse=false;
 cornerViewExtraDistanceMm=110;cornerViewExtraStartEncoder=0;cornerViewExtraOrigin=pose;
 cornerViewExtraTriedMask=0;cornerViewExtraDirection=-1;
 cornerViewStoppedFrames=0;locked=resolved=resumeSafe=arcSafe=false;
 commandSafe=true;maximumArcCheck=INFINITY;speed=0;collected=preflights=resumes=0;
}
int main(){int cases=0;
 reset();arcSafe=true;onlySafeArcSteering=35;cornerViewExtraTriedMask=4;
 cornerViewLastSearchMs=0;cornerViewSearchStartEncoder=0;encoder=-230;
 assert(chooseExtraView(pose)&&cornerViewExtraSteering==35&&
        (cornerViewExtraTriedMask&16)&&cornerViewExtraDistanceMm>=70);++cases;
 onlySafeArcSteering=999;
 reset();arcSafe=true;closerViewAvailable=true;cornerViewForwardTried=false;
 cornerViewLastSearchMs=0;cornerViewSearchStartEncoder=0;encoder=-230;
 assert(chooseExtraView(pose)&&cornerViewExtraDirection==1&&cornerViewForwardTried);++cases;
 reset();arcSafe=true;cornerViewForwardTried=cornerViewApproachTried=false;
 cornerViewLastSearchMs=0;encoder=-230;cornerViewExtraTriedMask=31;
 viewBeforeRange=640;viewAfterRange=480;
 assert(chooseExtraView(pose)&&cornerViewExtraDirection==1&&
        cornerViewApproachTried&&!cornerViewForwardTried);++cases;
 cornerViewLastSearchMs=0;viewAfterRange=365;
 assert(chooseExtraView(pose)&&cornerViewForwardTried);++cases;
 closerViewAvailable=false;
 for(float yaw:{-11.f,-6.f,6.f,11.f})for(float cross:{-24.f,-16.f,0.f,16.f,24.f}){
  reset();pose={-30,cross,yaw};encoder=-30;
  updateCornerView(true);assert(!locked&&speed==0&&cornerViewPhase==CORNER_VIEW_REBASE_BRAKE);
  now+=299;updateCornerView(true);assert(cornerViewPhase==CORNER_VIEW_REBASE_BRAKE);
  now+=1;updateCornerView(true);assert(cornerViewPhase==CORNER_VIEW_OBSERVE&&!locked);
  // No safe movement: continue collecting independent frames, never certify
  // empty or return to driving merely because an observation timed out.
  now+=2000;for(int i=0;i<6;++i){now+=80;updateCornerView(true);}
  assert(collected==6&&preflights>0&&!locked&&speed==0&&cornerViewPhase==CORNER_VIEW_OBSERVE);
  resolved=true;resumeSafe=false;updateCornerView(true);
  assert(!locked&&cornerViewPhase==CORNER_VIEW_OBSERVE&&resumes>0);
  resumeSafe=true;updateCornerView(true);
  assert(!locked&&cornerViewPhase==CORNER_VIEW_IDLE&&progressIndex==8&&!discoveryBlocked);
  ++cases;
 }
 for(auto p:{PositionEstimate{0,26,0},PositionEstimate{0,0,13},PositionEstimate{NAN,0,0}}){
  reset();pose=p;updateCornerView(true);assert(locked&&speed==0);++cases;
 }
 reset();encoder=6;updateCornerView(true);assert(locked);++cases; // wrong direction
 reset();now+=6001;updateCornerView(true);
 assert(!locked&&speed==0&&cornerViewPhase==CORNER_VIEW_REBASE_BRAKE);++cases;
 // Log 58 resumed the same 180 mm retreat repeatedly after gyro holds.
 reset();cornerViewDistanceMm=180;
 for(float travelled:{20.f,50.f,100.f,160.f}){
  now+=5600;encoder=pose.x_mm=-travelled;updateCornerView(true);
  assert(!locked&&speed<0&&cornerViewPhase==CORNER_VIEW_REVERSE);
 }
 now+=6100;encoder=pose.x_mm=-179.1f;updateCornerView(true);
 assert(!locked&&speed==0&&cornerViewPhase==CORNER_VIEW_OBSERVE);++cases;
 reset();commandSafe=false;updateCornerView(true);
 assert(!locked&&cornerViewPhase==CORNER_VIEW_REBASE_BRAKE&&speed==0);++cases;
 reset();cornerViewPhase=CORNER_VIEW_EXTRA_SETTLE;cornerViewExtraSteering=20;
 now+=301;updateCornerView(true);
 assert(!locked&&cornerViewPhase==CORNER_VIEW_REBASE_BRAKE&&speed==0);++cases;
 reset();cornerViewPhase=CORNER_VIEW_EXTRA_DRIVE;cornerViewExtraTriedMask=4;
 encoder=-110;now+=301;updateCornerView(true);
 assert(!locked&&cornerViewPhase==CORNER_VIEW_REBASE_BRAKE&&speed==0);++cases;
 assert(cornerViewOriginEncoder==-110&&cornerViewExtraTriedMask==0);
 reset();cornerViewPhase=CORNER_VIEW_EXTRA_DRIVE;cornerViewExtraTriedMask=4;
 encoder=-45;pose.heading_deg=8;now+=301;updateCornerView(true);
 assert(!locked&&cornerViewPhase==CORNER_VIEW_REBASE_BRAKE&&cornerViewExtraTriedMask==4);++cases;
 reset();cornerViewPhase=CORNER_VIEW_EXTRA_DRIVE;
 encoder=-131;now+=301;updateCornerView(true);
 assert(locked&&speed==0);++cases;
 reset();cornerViewPhase=CORNER_VIEW_EXTRA_DRIVE;arcSafe=true;
 updateCornerView(true);assert(!locked&&speed < -OBSTACLE_CORNER_VIEW_REVERSE_SPEED_MM_S);++cases;
 reset();cornerViewDistanceMm=180;encoder=-15;
 updateCornerView(true);assert(!locked&&speed < -OBSTACLE_CORNER_VIEW_REVERSE_SPEED_MM_S);
 obstacle_path_sensor_hold();now+=1700;obstacle_path_sensor_resume();
 updateCornerView(true);
 assert(!locked&&speed==-OBSTACLE_CORNER_VIEW_REVERSE_SPEED_MM_S&&cornerViewDistanceMm==180);++cases;
 maximumArcCheck=15;
 updateCornerView(true);assert(!locked&&speed == -OBSTACLE_CORNER_VIEW_REVERSE_SPEED_MM_S);++cases;
 reset();cornerViewPhase=CORNER_VIEW_EXTRA_SETTLE;cornerViewExtraDirection=1;arcSafe=true;
 now+=301;updateCornerView(true);
 assert(cornerViewPhase==CORNER_VIEW_EXTRA_DRIVE&&lastArcTravel==130);
 updateCornerView(true);assert(!locked&&speed==OBSTACLE_CORNER_VIEW_REVERSE_SPEED_MM_S&&lastArcTravel==15);
 encoder=110;updateCornerView(true);
 assert(!locked&&speed==0&&cornerViewPhase==CORNER_VIEW_REBASE_BRAKE);++cases;
 now+=301;updateCornerView(true);assert(cornerViewPhase==CORNER_VIEW_OBSERVE);
 resolved=true;resumeSafe=false;now+=601;updateCornerView(true);updateCornerView(true);
 assert(speed==0&&cornerViewPhase==CORNER_VIEW_OBSERVE);
 resumeSafe=true;updateCornerView(true);assert(!locked&&cornerViewPhase==CORNER_VIEW_IDLE);++cases;
 reset();cornerViewPhase=CORNER_VIEW_EXTRA_DRIVE;cornerViewExtraDirection=1;arcSafe=false;
 updateCornerView(true);assert(speed==0&&cornerViewPhase==CORNER_VIEW_REBASE_BRAKE);++cases;
 reset();cornerViewPhase=CORNER_VIEW_EXTRA_DRIVE;cornerViewExtraDirection=1;encoder=-6;
 updateCornerView(true);assert(speed==0&&locked);++cases;
 // Log 84 yaw jumps at zero displacement. Settle on a stable estimate;
 // a real change in encoder position while braking remains a fault.
 reset();cornerViewPhase=CORNER_VIEW_REBASE_BRAKE;
 pose.heading_deg=12.42f;now+=75;updateCornerView(true);
 assert(!locked&&cornerViewPhase==CORNER_VIEW_REBASE_BRAKE&&speed==0);
 now+=300;updateCornerView(true);
 assert(!locked&&cornerViewPhase==CORNER_VIEW_OBSERVE);++cases;
 reset();cornerViewPhase=CORNER_VIEW_REBASE_BRAKE;encoder=21;
 updateCornerView(true);assert(speed==0&&locked);++cases;
 reset();cornerViewPhase=CORNER_VIEW_OBSERVE;cornerViewDistanceMm=0;
 viewHasNoSign=resumeSafe=true;
 now+=14998;updateCornerView(true);++now;updateCornerView(true);
 assert(!discoveryAssumedEmptyMask&&resumes==0);
 ++now;updateCornerView(false);assert(resumes==0);
 updateCornerView(true);assert(discoveryAssumedEmptyMask==(1U<<3)&&
    !locked&&cornerViewPhase==CORNER_VIEW_IDLE);++cases;
 reset();cornerViewPhase=CORNER_VIEW_OBSERVE;cornerViewDistanceMm=0;
 now+=15000;updateCornerView(true);updateCornerView(true);
 assert(resumes==0&&!discoveryAssumedEmptyMask);
 viewHasNoSign=true;updateCornerView(true);
 assert(resumes==1&&!discoveryAssumedEmptyMask&&cornerViewPhase==CORNER_VIEW_OBSERVE);
 resumeSafe=true;now+=500;updateCornerView(true);
 assert(discoveryAssumedEmptyMask==(1U<<3)&&cornerViewPhase==CORNER_VIEW_IDLE);++cases;
 std::cout<<"LAP1 REOBSERVE "<<cases<<" PASS: soft mismatch brakes/searches; unresolved frames continue; unsafe join/hard faults stay stopped\n";
}
'''
    out=ROOT/'local_workspace/lap1-reobserve';out.mkdir(parents=True,exist_ok=True)
    cpp,exe=out/'check.cpp',out/'check.exe';cpp.write_text(source)
    subprocess.run([shutil.which('g++'),'-std=c++17','-O2','-I',str(ROOT/'include'),
                    str(cpp),'-o',str(exe)],check=True)
    result=subprocess.run([str(exe)],text=True,capture_output=True)
    (out/'output.txt').write_text(result.stdout+result.stderr);print(result.stdout,end='')
    if result.returncode:print(result.stderr,end='')
    raise SystemExit(result.returncode)


if __name__=='__main__':main()
