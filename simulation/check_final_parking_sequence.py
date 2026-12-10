"""Actual final-parking state machine with CAD motion and ideal cone ToF.
Run check_later_laps.py first to regenerate the shared production fixture.
Exercises brake/servo resume, approach, dual-marker scan, capture, seven
segments and final containment. Uses independent physical/estimated poses,
initial lateral bias of +/-40 mm and scan-stage X registration errors of
+/-180 mm (injected after the swept approach),
and mixed wall/marker returns. Nominal longitudinal poses must park; large
longitudinal perturbations may be safely rejected, but must never collide or
claim completion outside the bay. Hardware lag/slip/reflections are excluded.
"""
import shutil,subprocess,sys
from check_cw_start_planner import ROOT
from check_connector_servo_resume import block
from check_later_laps import later_lap_fixture

def fixture_source():
    source=(ROOT/'src/final_parking.cpp').read_text()
    fixture=later_lap_fixture().split('int main()')[0]
    # Parking owns the hardware encoder adapter. Keep a declaration for the
    # preceding route functions instead of defining a second get_distance().
    fixture=fixture.replace('float get_distance(){return simulatedEncoderMm;}',
                            'float get_distance();')
    fixture=fixture.replace('void resetState(){',
        'void resetHostServo();\nvoid resetState(){resetHostServo();')
    path=(ROOT/'src/obstacle_path.cpp').read_text()
    header=(ROOT/'include/final_parking.h').read_text()
    fixture+=block(header,header.index('enum class ParkingApproach'))+';\n'
    fixture+=block(path,path.index('bool obstacle_path_parking_approach_target('))
    fixture+=r'''
#include <sstream>
PositionEstimate hostPose,truePose;float encoder=0;unsigned long hostTime=0;
unsigned long framePeriod=30;
enum {DC_DISABLED,DC_ENABLED,DC_HOLDING};int dc_state=DC_HOLDING,command=0,steeringCommand=0,set_degree=0;
bool servo_disabled=true;float current_speed=0,measured_speed=0;
float last_loop_time=.01f;
struct Logger {std::ostringstream lines;int writes=0;
 size_t remaining()const{return 196608;}
 template<class T>void print(T x){lines<<x;}template<class T>void print(T x,int){lines<<x;}
 template<class T>void println(T x){lines<<x<<"\n";}template<class T>void println(T x,int){lines<<x<<"\n";}void println(){lines<<"\n";}
 void write_to_usb(){++writes;}} robot_logger;
unsigned long speed_measurement_count=0;bool hostSpeedSamples=true;
unsigned long millis(){return hostTime;}float get_distance(){if(hostSpeedSamples)speed_measurement_count=hostTime/50;return encoder;}
PositionEstimate get_position_struct(){return hostPose;}
bool hostGyroHealthy=true;bool gyro_is_healthy(){return hostGyroHealthy;}
void position_apply_xy_correction(float x,float y){hostPose.x_mm+=x;hostPose.y_mm+=y;}
void position_reset(float x,float y,float h){hostPose.x_mm=x;hostPose.y_mm=y;hostPose.heading_deg=h;}
void stop(bool hold){dc_state=hold?DC_HOLDING:DC_DISABLED;command=0;current_speed=measured_speed=0;servo_disabled=true;}
void set_speed(int speed){command=speed;dc_state=DC_ENABLED;current_speed=measured_speed=speed;}
void set_steering(int angle){steeringCommand=set_degree=angle;}
struct HostServo {void write(int angle){steeringCommand=angle-SERVO_CENTER;}} servo;
@@STEER@@
void resetHostServo(){servo_last_command=1000;servo_last_command_ms=0;}
struct ObstacleSeatInfo {bool confirmed=false,red=false;float xMm=0,yMm=0;};
uint8_t obstacle_path_seat_count(){return 24;}
bool obstacle_path_get_seat(uint8_t i,ObstacleSeatInfo &s){s.confirmed=seats[i].confirmed;s.red=seats[i].red;s.xMm=seats[i].x;s.yMm=seats[i].y;return true;}
void update_gyro(){}
bool obstacle_path_sample_pose_clearance(uint8_t i,float x,float y,float h,ObstacleClearanceSample &s){return calculateClearanceAtPose(seats[i],x,y,h,s);}
enum TofSensor {TOF_LEFT,TOF_RIGHT,TOF_REAR};
struct TofObjectDiagnostic{int16_t distance_mm=0;bool hardware_valid=true,filter_accepted=true;};
struct TofDiagnosticSnapshot{uint8_t stored_object_count=0;TofObjectDiagnostic objects[4];uint32_t sequence=0,sampled_ms=0;float selected_raw_distance_mm=0,filtered_distance_mm=0,selected_signal_mcps=1,selected_sigma_mm=1;};
bool get_tof_diagnostic_snapshot(TofSensor,TofDiagnosticSnapshot &);
namespace parking_module {
void final_parking_sensor_hold();
'''
    motor=(ROOT/'src/motor_control.cpp').read_text()
    fixture=fixture.replace('@@STEER@@',motor[motor.index('static int servo_last_command'):motor.index('void set_steering(int angle)')])
    # Arduino/sensor headers are supplied by the host adapter above.
    fixture+=source[source.index('#define Serial robot_logger'):]
    # Preserve the old radial-cone model only as a host sensor adapter and a
    # negative control. Production now projects marker edges onto their plane.
    fixture+=r'''
BeamFootprint beamFootprint(TofSensor sensor,float rangeMm,const PositionEstimate &pose){
 const float localX=sensor==TOF_LEFT?OBSTACLE_TOF_LEFT_LOCAL_X_MM:OBSTACLE_TOF_RIGHT_LOCAL_X_MM;
 const float localY=sensor==TOF_LEFT?OBSTACLE_TOF_LEFT_LOCAL_Y_MM:OBSTACLE_TOF_RIGHT_LOCAL_Y_MM;
 const float h=pose.heading_deg*PI/180;
 const float sx=pose.x_mm+cosf(h)*localX-sinf(h)*localY;
 const float ray=h+(sensor==TOF_LEFT?.5f*PI:-.5f*PI);
 const float half=.5f*OBSTACLE_PARKING_EXIT_TOF_DETECTION_FOV_DEG*PI/180;
 const float x1=sx+rangeMm*cosf(ray-half),x2=sx+rangeMm*cosf(ray+half);
 return {fminf(x1,x2),fmaxf(x1,x2)};
}
}
#undef Serial
'''
    fixture+=r'''
float hostWallRangeOverride=NAN;
float hostForegroundRangeOverride=NAN;
float hostRearRange=NAN;
bool get_tof_diagnostic_snapshot(TofSensor sensor,TofDiagnosticSnapshot &s){
 s.sequence=hostTime/framePeriod;s.sampled_ms=s.sequence*framePeriod;
 if(sensor==TOF_REAR){
  if(!isfinite(hostRearRange))return false;
  s.selected_raw_distance_mm=hostRearRange;
  return true;
 }
 if(isfinite(hostWallRangeOverride)){
  s.selected_raw_distance_mm=hostWallRangeOverride;s.stored_object_count=1;
  s.objects[0].distance_mm=static_cast<int16_t>(hostWallRangeOverride);
  if(isfinite(hostForegroundRangeOverride)){
   s.stored_object_count=2;s.objects[1].distance_mm=static_cast<int16_t>(hostForegroundRangeOverride);
  }
  return true;
 }
 const float markerRange=parking_module::expectedOuterWallRange(sensor,truePose)-OBSTACLE_PARKING_WIDTH_MM;
 auto footprint=parking_module::beamFootprint(sensor,markerRange,truePose);
 bool fixed=footprint.maximumX>=OBSTACLE_PARKING_FIXED_INNER_FACE_X_MM&&
            footprint.minimumX<=OBSTACLE_PARKING_FIXED_DOTTED_LINE_X_MM;
 bool moving=footprint.maximumX>=OBSTACLE_PARKING_NOMINAL_MOVING_INNER_FACE_X_MM-OBSTACLE_PARKING_LIMIT_THICKNESS_MM&&
             footprint.minimumX<=OBSTACLE_PARKING_NOMINAL_MOVING_INNER_FACE_X_MM;
 s.selected_raw_distance_mm=(fixed||moving)?markerRange:parking_module::expectedOuterWallRange(sensor,truePose);
 s.stored_object_count=1;s.objects[0].distance_mm=static_cast<int16_t>(s.selected_raw_distance_mm);
 if(fixed||moving){s.stored_object_count=2;s.objects[1].distance_mm=static_cast<int16_t>(parking_module::expectedOuterWallRange(sensor,truePose));s.selected_raw_distance_mm=s.objects[1].distance_mm;}
 return true;
}
'''
    return fixture


def main():
    fixture=fixture_source()
    fixture+=r'''
bool checkCwRailCaptureLog67(){
 namespace park=parking_module;
 routeTurnSign=-1;resetState();baseline();park::final_parking_reset();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 park::routeTurnSign=-1;park::outerSensor=TOF_LEFT;park::scanPhase=5;park::scanFieldSign=-1;
 park::measuredFixedInsideX=560.3f;park::measuredMovingInsideX=316.55f;
 park::latestWallPose={199.0f,-1212.4f,180.0f};
 park::latestWallRange=263.0f;park::stoppedWallFrames=3;
 if(!park::applyScanLocalization()||fabsf(park::captureTargetX-201.25f)>0.1f)return false;
 park::measuredFixedInsideX=560.3f;park::measuredMovingInsideX=316.55f;
 park::cwClearMovingInsideX=306.55f;
 const bool refined=park::applyScanLocalization()&&fabsf(park::captureTargetX-191.25f)<0.1f;
 const bool ok=refined;
 std::cout<<"LOG67 CW rail capture "<<(ok?"PASS":"FAIL")<<"\n";
 return ok;
}

bool checkCwLeftWallLogs95And96(){
 namespace park=parking_module;
 routeTurnSign=-1;resetState();baseline();park::final_parking_reset();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 for(int id:{0,7,10,12,17,18,22}){
  seats[id].confirmed=true;seats[id].red=id==0||id==17||id==18;
 }
 park::routeTurnSign=-1;park::outerSensor=TOF_LEFT;park::scanFieldSign=1;
 park::selectedApproach=ParkingApproach::CwAfterRed;
 park::state=park::FP_SCAN_DRIVE;park::scanPhase=1;
 park::scanWallRegistered=park::scanLineEstablished=true;
 hostTime=1000;framePeriod=30;
 hostPose={310.3f,-1210.3f,180.3f};
 const float y=hostPose.y_mm;
 if(park::earlyWallReferenceClearOfMarkers(hostPose))return false;
 hostWallRangeOverride=251;
 for(int i=0;i<4;++i){hostTime+=30;if(park::updateOuterWallReference(false))return false;}
 hostWallRangeOverride=235;hostTime+=30;
 if(park::updateOuterWallReference(false)||park::updateOuterWallReference(false))return false;
 hostTime+=30;
 if(!park::updateOuterWallReference(false)||fabsf(hostPose.y_mm-y+2.0f)>.1f)return false;
 const float trimmedY=hostPose.y_mm;
 hostForegroundRangeOverride=85;hostTime+=30;
 if(park::updateOuterWallReference(false)||hostPose.y_mm!=trimmedY)return false;
 hostForegroundRangeOverride=NAN;hostWallRangeOverride=185;hostTime+=30;
 if(park::updateOuterWallReference(false)||hostPose.y_mm!=trimmedY)return false;
 hostWallRangeOverride=NAN;

 float gapAtFirstRail[2]={};
 for(int adaptive:{0,1}){
  encoder=0;park::final_parking_reset();hostTime=1000;
  park::routeTurnSign=-1;park::outerSensor=TOF_LEFT;park::scanFieldSign=1;
  park::selectedApproach=adaptive?ParkingApproach::CwAfterRed:ParkingApproach::Unbound;
  park::state=park::FP_SCAN_DRIVE;park::scanPhase=1;park::stateStartMs=hostTime;
  park::scanArmed=park::scanWallRegistered=park::scanLineEstablished=true;
  hostPose={-48.4f,-1214.9f,184.4f};truePose=hostPose;
  truePose.x_mm-=93.6f;truePose.y_mm-=4.0f;
  set_speed(-84);
  float drift=0;
  for(int tick=0;tick<600&&park::scanPhase<2&&!park::final_parking_aborted();++tick){
   park::final_parking_update(-1);steer(set_degree);
   if(dc_state==DC_ENABLED){
    const float travel=command*.02f;encoder+=travel;
    park::advanceParkingPose(hostPose,steeringCommand,travel);
    park::advanceParkingPose(truePose,steeringCommand,travel);
    const float nextDrift=20.0f*clampFloat((hostPose.x_mm+20.0f)/300.0f,0.0f,1.0f);
    truePose.y_mm-=nextDrift-drift;drift=nextDrift;
    if(adaptive&&!park::parkingEntryPoseSafe(truePose,steeringCommand))return false;
   }
   hostTime+=20;
  }
  if(park::scanPhase<2)return false;
  gapAtFirstRail[adaptive]=30.0f+truePose.y_mm-park::parkingScanLineY();
 }
 std::cout<<"LOG95/96 first rail nominal side clearance old/new="<<gapAtFirstRail[0]
          <<"/"<<gapAtFirstRail[1]<<" mm\n";
 encoder=0;stop(false);
 return gapAtFirstRail[1]>=17.0f&&gapAtFirstRail[1]>=gapAtFirstRail[0]+6.0f;
}

bool checkCwLeftApproachLog97(){
 namespace park=parking_module;
 routeTurnSign=-1;resetState();baseline();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 for(int id:{0,7,10,12,17,18,22}){
  seats[id].confirmed=true;seats[id].red=id==0||id==17||id==18;
 }
 float gap[2]={};
 for(int staged:{0,1}){
  encoder=0;park::final_parking_reset();hostTime=1000;framePeriod=30;
  hostPose={176.1f,-881.2f,222.5f};truePose=hostPose;
  truePose.x_mm-=104.9f;truePose.y_mm+=21.6f;
  park::final_parking_bind_approach(ParkingApproach::CwAfterRed);
  set_speed(150);
  if(!park::final_parking_try_corner_approach(-1,false)||park::cwLeftRailOffsetMm!=14.0f)return false;
  if(!staged)park::cwLeftRailOffsetMm=0;
  float drift=0;
  for(int tick=0;tick<1800&&park::state!=park::FP_FIXED_SETTLE&&!park::final_parking_aborted();++tick){
   park::final_parking_notify_lap_finish(true);
   park::final_parking_update(-1);steer(set_degree);
   if(dc_state==DC_ENABLED){
    const float travel=command*.02f;encoder+=travel;
    park::advanceParkingPose(hostPose,steeringCommand,travel);
    park::advanceParkingPose(truePose,steeringCommand,travel);
    if(park::state==park::FP_SCAN_DRIVE){
     const float amount=22.0f*clampFloat((hostPose.x_mm+60.0f)/410.0f,0.0f,1.0f);
     truePose.y_mm-=amount-drift;drift=amount;
     if(gap[staged]==0&&truePose.x_mm>=197.5f)
      gap[staged]=30.0f+truePose.y_mm-park::parkingScanLineY();
    }
    if(staged&&!park::parkingEntryPoseSafe(truePose,steeringCommand))return false;
   }
   hostTime+=20;
  }
  if(park::state!=park::FP_FIXED_SETTLE||!park::fixedEntryCaptureReady(hostPose)||
     fabsf(park::captureLineY-park::parkingScanLineY())>.01f)return false;
 }
 encoder=0;stop(false);
 std::cout<<"LOG97 first rail side clearance old/new="<<gap[0]<<"/"<<gap[1]<<" mm\n";
 return gap[1]>=22.0f&&gap[1]>=gap[0]+7.0f;
}

bool checkCloseCwWallLog70(){
 namespace park=parking_module;
 routeTurnSign=-1;resetState();baseline();park::final_parking_reset();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 for(const int seat:{0,4,8,13,16,19})seats[seat].confirmed=true;
 park::routeTurnSign=-1;park::outerSensor=TOF_LEFT;park::scanFieldSign=-1;
 park::scanArmed=park::scanLineEstablished=true;park::state=park::FP_SCAN_DRIVE;
 hostTime=1000;park::stateStartMs=hostTime;encoder=0;stop(false);framePeriod=30;
 hostPose={912.4f,-1210.3f,185.7f};truePose=hostPose;truePose.y_mm-=84.0f;
 hostWallRangeOverride=park::expectedOuterWallRange(TOF_LEFT,truePose);
 park::final_parking_update(-1);
 const bool waiting=park::state==park::FP_SCAN_DRIVE&&!park::cwCloseWallRecovery;
 hostTime+=60;park::final_parking_update(-1);
 const bool held=park::state==park::FP_SCAN_ALIGN_BRAKE&&dc_state==DC_HOLDING&&
  fabsf(hostPose.y_mm-truePose.y_mm)<2.0f;
 hostWallRangeOverride=NAN;
 for(int tick=0;tick<1400&&park::state!=park::FP_SCAN_SETTLE&&!park::final_parking_aborted();++tick){
  hostTime+=20;park::final_parking_update(-1);steer(set_degree);
  if(dc_state==DC_ENABLED){
   const float ds=command*.02f;encoder+=ds;
   park::advanceParkingPose(hostPose,steeringCommand,ds);
   park::advanceParkingPose(truePose,steeringCommand,ds);
  }
 }
 const bool ok=waiting&&held&&park::state==park::FP_SCAN_SETTLE&&park::linePoseReady(truePose,park::parkingScanLineY());
 std::cout<<"LOG70 CW minimum wall range "<<(ok?"PASS":"FAIL")
  <<" waiting/held/state="<<waiting<<"/"<<held<<"/"<<int(park::state)
  <<" error_y="<<truePose.y_mm-park::parkingScanLineY()<<"\n";
 if(!ok)std::cout<<robot_logger.lines.str();
 return ok;
}

bool checkLoggedCapture(int dir){
 namespace park=parking_module;
 routeTurnSign=dir;resetState();baseline();park::final_parking_reset();park::routeTurnSign=dir;
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 const int cw[]={0,4,7,10,14,21},ccw[]={1,5,8,15,19,22};
 for(int i=0;i<6;++i)seats[dir<0?cw[i]:ccw[i]].confirmed=true;
 hostPose=dir<0?PositionEstimate{244.4f,-1179.9f,180.1f}:PositionEstimate{145.8f,-1231.6f,2.1f};
 park::measuredGapMm=dir<0?233.8f:259.4f;
 park::scanPhase=5;
 park::captureTargetX=dir<0?219.74f:480.86f;
 park::captureFieldMotionSign=dir;
 if(!park::chooseRegisteredCapture(hostPose) || park::captureAlignPending!=(dir<0))
  return false;
 bool align=park::captureAlignPending;
 int sign=align?1:park::captureFieldMotionSign;
 for(int mm=0;mm<=650;++mm){
  if(align && hostPose.x_mm>=park::captureTargetX+80.0f &&
      park::linePoseReady(hostPose,park::captureLineY)){align=false;sign=-1;}
  if(!align && fabsf(hostPose.x_mm-park::captureTargetX)<=1.5f){
   std::cout<<"LOGGED CAPTURE dir/travel/line_y "<<dir<<"/"<<mm<<"/"<<park::captureLineY<<"\n";
   return park::fixedEntryCaptureReady(hostPose);
  }
  int steering=0;
  if(!park::captureSteering(hostPose,sign,steering))return false;
  park::advanceParkingPose(hostPose,steering,park::motorDirectionForFieldMotion(sign));
 }
 return false;
}

bool checkMixedStoppedWallLog23(){
 namespace park=parking_module;
 routeTurnSign=-1;resetState();baseline();park::final_parking_reset();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 park::routeTurnSign=-1;park::outerSensor=TOF_LEFT;
 park::measuredFixedInsideX=496.0f;park::state=park::FP_SCAN_DRIVE;park::scanPhase=3;
 framePeriod=30;hostTime=89405;hostPose={393.5f,-1208.8f,178.0f};
 hostWallRangeOverride=252.0f;
 if(!park::updateOuterWallReference(false))return false;
 park::measuredMovingInsideX=255.3f;park::state=park::FP_SCAN_BRAKE;park::scanPhase=5;
 hostPose={258.1f,-1206.8f,180.5f};
 hostWallRangeOverride=241.5f;hostTime=92040;
 const bool mixedFan=!park::registeredRailFanClear(hostPose,true);
 const bool refreshed=park::refreshStoppedScanWallReference();
 hostWallRangeOverride=NAN;
 if(!mixedFan||!refreshed||park::latestWallRange!=252.0f||!park::applyScanLocalization()||
    !park::chooseRegisteredCapture(hostPose)||park::captureAlignPending)return false;
 std::cout<<"LOG23 CLEAR GAP WALL PASS; direct capture without alignment return\n";
 return true;
}

bool checkCcwRailApproachLog28(){
 namespace park=parking_module;
 routeTurnSign=1;resetState();baseline();park::final_parking_reset();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 for(int i:{1,5,9,14,19,22}){seats[i].confirmed=seats[i].injected=true;seats[i].red=i!=1&&i!=9;}
 learned();
 park::routeTurnSign=1;park::outerSensor=TOF_RIGHT;
 PositionEstimate arrival{-172.1f,-881.8f,317.7f};
 if(!park::chooseParkingApproach(arrival)||!park::approachSmoothCcw)
  return false;
 bool outer=false;int maximum=0;PositionEstimate sample=arrival;int result=0;
 for(int n=0;n<1200&&result==0;++n){
  if(outer){
   int steering=0;
   if(!park::parkingApproachSteering(sample,true,steering))return false;
   maximum=std::max(maximum,abs(steering));
  }
  result=park::advanceApproachPreflight(sample,outer);
 }
 if(result!=1||maximum>22)return false;

 hostTime=1000;framePeriod=30;encoder=0;stop(true);
 hostPose={685.9f,-1209.8f,359.2f};
 truePose=hostPose;
 truePose.y_mm+=175.0f-park::expectedOuterWallRange(TOF_RIGHT,hostPose);
 park::state=park::FP_APPROACH_BRAKE;park::stateStartMs=hostTime;
 robot_logger.writes=0;robot_logger.lines.str("");robot_logger.lines.clear();
 bool continued=false;
 float clearX=0.0f;
 for(int n=0;n<4000&&park::state!=park::FP_FIXED_SETTLE&&!park::final_parking_aborted();++n){
  // Keep the short return ambiguous until the whole fan clears the rails.
  hostWallRangeOverride=park::scanWallRegistered?NAN:175.0f;
  park::final_parking_update(1);steer(set_degree);
  const bool clearing=park::state==park::FP_APPROACH_WALL_CLEAR;
  continued|=clearing;
  if(clearX==0 && park::scanWallRegistered)clearX=hostPose.x_mm;
  if(dc_state==DC_ENABLED){
   if(clearing && (command<=0||abs(set_degree)>10))return false;
   if(!park::parkingEntryPoseSafe(truePose,steeringCommand))return false;
   const float ds=command*.02f;encoder+=ds;
   park::advanceParkingPose(hostPose,steeringCommand,ds);
   park::advanceParkingPose(truePose,steeringCommand,ds);
  }
  hostTime+=20;
 }
 hostWallRangeOverride=NAN;
 hostPose=truePose;
 const bool ok=continued&&clearX>685.9f&&park::state==park::FP_FIXED_SETTLE&&
  park::fixedEntryCaptureReady(hostPose)&&robot_logger.writes==0;
 std::cout<<"LOG28 progressive approach max_servo="<<maximum<<" "
  <<(ok?"PASS":"FAIL")<<" clear_x="<<clearX<<" state="<<int(park::state)<<"\n";
 if(!ok)std::cout<<robot_logger.lines.str();
 return ok;
}

bool checkEarlyCwWallRegistration(){
 namespace park=parking_module;
 routeTurnSign=-1;resetState();baseline();park::final_parking_reset();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 park::routeTurnSign=-1;park::outerSensor=TOF_LEFT;park::scanFieldSign=1;
 park::state=park::FP_LEFT_TO_WALL;
 hostTime=1000;park::stateStartMs=hostTime;framePeriod=30;encoder=0;stop(false);
 hostPose={-180.0f,park::parkingScanLineY()+42.0f,178.0f};
 truePose=hostPose;truePose.y_mm-=39.0f;
 hostWallRangeOverride=park::expectedOuterWallRange(TOF_LEFT,truePose);
 park::final_parking_update(-1);
 const bool waiting=park::state==park::FP_LEFT_TO_WALL&&!park::scanWallRegistered;
 hostTime+=60;
 park::final_parking_update(-1);
 hostWallRangeOverride=NAN;
 return waiting&&park::scanWallRegistered&&fabsf(hostPose.y_mm-truePose.y_mm)<2.0f;
}

bool checkRollingWallTrimLog62(){
 namespace park=parking_module;
 routeTurnSign=1;resetState();baseline();park::final_parking_reset();
 park::routeTurnSign=1;park::outerSensor=TOF_RIGHT;
 park::state=park::FP_CORNER_TO_WALL;
 park::scanWallRegistered=park::scanLineEstablished=true;
 hostTime=1000;framePeriod=30;
 hostPose={-658.8f,-1207.3f,0.4f};
 truePose=hostPose;truePose.y_mm+=35.0f;
 hostWallRangeOverride=park::expectedOuterWallRange(TOF_RIGHT,truePose);
 const float initialY=hostPose.y_mm;
 const bool waiting=!park::updateOuterWallReference(false) && hostPose.y_mm==initialY;
 hostTime+=60;
 const bool stepped=park::updateOuterWallReference(false) &&
  fabsf(hostPose.y_mm-initialY-4.0f)<0.1f;
 for(int frame=0;frame<20;++frame){
  hostTime+=60;
  park::updateOuterWallReference(false);
 }
 hostWallRangeOverride=NAN;
 const bool ok=waiting&&stepped&&fabsf(hostPose.y_mm-truePose.y_mm)<5.0f;
 std::cout<<"LOG62 rolling wall correction "<<(ok?"PASS":"FAIL")
  <<" waiting="<<waiting<<" stepped="<<stepped
  <<" error_mm="<<hostPose.y_mm-truePose.y_mm<<"\n";
 return ok;
}

bool checkCwWallTrimLog90(){
 namespace park=parking_module;
 park::final_parking_reset();
 park::routeTurnSign=-1;park::outerSensor=TOF_LEFT;park::scanFieldSign=-1;
 park::state=park::FP_SCAN_DRIVE;
 park::scanWallRegistered=park::scanLineEstablished=true;
 park::measuredFixedInsideX=601.1f;park::measuredMovingInsideX=360.7f;
 hostTime=1000;framePeriod=30;
 hostPose={520.0f,-1209.7f,179.9f};park::scanPhase=3;
 hostWallRangeOverride=307;
 const float initialY=hostPose.y_mm;
 if(!park::registeredRailFanClear(hostPose,false) || park::updateOuterWallReference(false))return false;
 hostTime+=60;
 if(!park::updateOuterWallReference(false) || fabsf(hostPose.y_mm-initialY-4.0f)>.1f)return false;
 hostPose.x_mm=613.0f;hostTime+=60;
 if(park::registeredRailFanClear(hostPose,false) || park::updateOuterWallReference(false))return false;
 hostPose={199.4f,initialY,179.9f};park::scanPhase=5;
 hostWallRangeOverride=341;hostTime+=60;
 if(!park::registeredRailFanClear(hostPose,true) || park::updateOuterWallReference(false))return false;
 const float before=341-park::expectedOuterWallRange(TOF_LEFT,hostPose);
 for(int frame=0;frame<17;++frame){
  hostTime+=60;
  const float y=hostPose.y_mm;
  if(!park::updateOuterWallReference(false) || hostPose.y_mm-y>4.1f)return false;
 }
 const float after=341-park::expectedOuterWallRange(TOF_LEFT,hostPose);
 PositionEstimate projected=hostPose;
 const int steer=park::fieldLineSteering(hostPose,-1,park::parkingScanLineY());
 park::advanceParkingPose(projected,steer,40.0f*park::motorDirectionForFieldMotion(-1));
 const bool steersTowardsWall=projected.y_mm<hostPose.y_mm;
 park::routeTurnSign=1;hostTime+=60;
 const bool ccwUnchanged=!park::updateOuterWallReference(false);
 hostWallRangeOverride=NAN;
 std::cout<<"LOG90 CW wall residual before/after="<<before<<"/"<<after<<" mm\n";
 return before>80 && after<25 && steersTowardsWall && ccwUnchanged;
}

bool checkCwCornerEntryLogs91And92(){
 namespace park=parking_module;
 routeTurnSign=-1;resetState();baseline();park::final_parking_reset();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 for(int i:{2,10,12,18}){
  seats[i].confirmed=seats[i].injected=true;seats[i].red=i!=10;
 }
 park::routeTurnSign=-1;park::outerSensor=TOF_LEFT;park::scanFieldSign=-1;
 for(PositionEstimate start: {PositionEstimate{1011.2f,-466.8f,267.0f},
                              PositionEstimate{1056.8f,-465.9f,256.3f}}){
  float turnY[2]={};
  for(int updated:{0,1}){
   park::selectedApproach=updated?ParkingApproach::CwCorner:ParkingApproach::Unbound;
   if(!park::chooseCornerWallApproach(start,true,false))return false;
   PositionEstimate p=start;
   for(int mm=0;mm<1150;mm+=5){
    if(p.heading_deg>=180 && p.heading_deg<=230){turnY[updated]=p.y_mm;break;}
    park::advanceParkingPose(p,park::cornerWallSteering(p,true,park::cornerUsesWideLine),5);
    if(p.heading_deg<0)p.heading_deg+=360;
   }
  }
  std::cout<<"LOG91/92 CW Y at 230 deg, old/new="<<turnY[0]<<"/"<<turnY[1]<<" mm\n";
  if(turnY[0]==0 || turnY[1]-turnY[0]<30)return false;
 }
 park::state=park::FP_CORNER_TO_WALL;
 hostPose={910.0f,-1165.0f,205.0f};truePose=hostPose;truePose.y_mm-=40.0f;
 hostWallRangeOverride=park::expectedOuterWallRange(TOF_LEFT,truePose);
 hostTime=1000;framePeriod=30;
 if(park::updateOuterWallReference(true))return false;
 hostTime+=60;
 if(!park::updateOuterWallReference(true) || fabsf(hostPose.y_mm-truePose.y_mm)>3.0f)return false;
 hostWallRangeOverride=NAN;
 for(int log:{91,92}){
  park::final_parking_reset();
  park::selectedApproach=ParkingApproach::CwCorner;
  park::routeTurnSign=-1;park::outerSensor=TOF_LEFT;park::scanFieldSign=-1;
  park::state=park::FP_SCAN_DRIVE;park::scanPhase=5;park::cornerFinishPending=true;
  park::scanArmed=park::scanWallRegistered=park::scanLineEstablished=true;
  park::measuredFixedInsideX=log==91?599.2f:558.2f;
  park::measuredMovingInsideX=log==91?355.4f:317.9f;
  park::cwClearMovingInsideX=log==91?349.8f:313.5f;
  const float stopX=park::cwCornerCaptureScanX();
  const float scanY=park::parkingScanLineY();
  hostPose={stopX+12,scanY,180};
  const float oldStop=log==91?192.3f:195.4f;
  PositionEstimate finish={stopX-1.0f,scanY,180};
  if(finalCornerVehicleClear(finish))return false;
  park::final_parking_adjust_lap_finish_pose(finish);
  if(!finalCornerVehicleClear(finish) || fabsf(hostPose.x_mm-stopX-12)>.05f)return false;
  hostTime=1000;park::stateStartMs=hostTime;framePeriod=30;encoder=0;
  hostWallRangeOverride=park::expectedOuterWallRange(TOF_LEFT,hostPose);
  park::final_parking_update(-1);
  if(park::state!=park::FP_SCAN_DRIVE || command<=0)return false;
  park::final_parking_notify_lap_finish(true);
  hostPose.x_mm=stopX-1.0f;hostTime+=60;
  park::final_parking_update(-1);
  hostWallRangeOverride=NAN;
  if(park::state!=park::FP_SCAN_BRAKE || command!=0 || stopX-oldStop<80)return false;
  park::captureRegistered=true;park::captureTargetX=finish.x_mm;park::captureLineY=scanY;
  if(!park::fixedEntryCaptureReady(finish))return false;
  finish.heading_deg+=5.0f;
  if(park::fixedEntryCaptureReady(finish))return false;
  std::cout<<"LOG91/92 measured rear-edge stop: old/new="<<oldStop<<"/"<<stopX<<" mm\n";
 }
 for(int log:{91,92})for(bool biased:{false,true}){
  park::final_parking_reset();
  park::final_parking_bind_approach(ParkingApproach::CwCorner);
  hostTime=1000;encoder=0;framePeriod=30;set_speed(205);
  hostPose=log==91?PositionEstimate{1011.2f,-466.8f,267.0f}:
                   PositionEstimate{1056.8f,-465.9f,256.3f};
  truePose=hostPose;
  if(biased){truePose.x_mm-=log==91?119.2f:78.2f;truePose.y_mm-=40.0f;}
  if(!park::final_parking_try_corner_approach(-1,true))return false;
  for(int tick=0;tick<3000&&!park::final_parking_aborted()&&park::state!=park::FP_FIXED_SETTLE;++tick){
   auto finish=hostPose;
   park::final_parking_adjust_lap_finish_pose(finish);
   park::final_parking_notify_lap_finish(finalCornerVehicleClear(finish));
   park::final_parking_update(-1);steer(set_degree);
   if(dc_state==DC_ENABLED){
    const float travel=command*.02f;encoder+=travel;
    park::advanceParkingPose(hostPose,steeringCommand,travel);
    park::advanceParkingPose(truePose,steeringCommand,travel);
    if(!park::parkingEntryPoseSafe(truePose,steeringCommand))return false;
   }
   hostTime+=20;
  }
  if(park::state!=park::FP_FIXED_SETTLE)return false;
 }
 std::cout<<"LOG91/92 four rolling handoffs reached the fixed entry safely\n";
 encoder=0;stop(false);
 return true;
}

bool checkRollingWallLog40(){
 namespace park=parking_module;
 routeTurnSign=1;resetState();baseline();park::final_parking_reset();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 park::routeTurnSign=1;park::outerSensor=TOF_RIGHT;park::approachSmoothCcw=true;
 park::approachOuterShiftX=350;park::state=park::FP_APPROACH_OUTER;
 hostTime=1000;park::stateStartMs=hostTime;framePeriod=30;encoder=0;stop(true);
 hostPose={817.4f,-1212.3f,358.9f};truePose=hostPose;truePose.y_mm-=66;
 hostWallRangeOverride=185.0f;
 park::final_parking_update(1);
 const bool waiting=park::state==park::FP_APPROACH_OUTER && !park::scanWallRegistered;
 hostTime+=60;
 park::final_parking_update(1);
 hostWallRangeOverride=NAN;
 const bool corrected=park::scanWallRegistered && hostPose.y_mm<-1270.0f &&
   park::state==park::FP_APPROACH_OUTER && dc_state==DC_ENABLED;
 if(waiting&&corrected)std::cout<<"LOG40 CLEAR FAN WALL REGISTERED WHILE MOVING PASS\n";
 return waiting&&corrected;
}


void startCapture(int dir,float gap,float headingError,float lineOffset=0){
 namespace park=parking_module;
 routeTurnSign=dir;resetState();baseline();park::final_parking_reset();park::routeTurnSign=dir;
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 hostTime=1000;encoder=0;stop(true);
 robot_logger.lines.str("");robot_logger.lines.clear();robot_logger.writes=0;
 park::scanPhase=5;park::outerSensor=dir<0?TOF_LEFT:TOF_RIGHT;
 park::measuredGapMm=gap;
 park::captureLineY=park::parkingScanLineY();
 park::captureTargetX=dir>0?park::movingInsideFaceX()+park::captureRearAxleLocalX()
  :OBSTACLE_PARKING_FIXED_INNER_FACE_X_MM-park::captureRearAxleLocalX();
 truePose=hostPose={park::captureTargetX,park::captureLineY+lineOffset,
  park::baseHeadingDeg()+headingError};
 park::state=park::FP_CAPTURE_BRAKE;park::stateStartMs=hostTime;
}

bool checkCaptureTolerance(int dir,float headingError){
 namespace park=parking_module;
 startCapture(dir,247.5f,headingError);
 if(headingError==0){
  const float rearX=hostPose.x_mm-dir*OBSTACLE_FINAL_PARKING_REAR_OVERHANG_MM;
  const float entryFace=dir>0?OBSTACLE_PARKING_FIXED_INNER_FACE_X_MM:park::movingInsideFaceX();
  if(fabsf(rearX-entryFace)>.01f)return false;
 }
 hostTime+=OBSTACLE_FINAL_PARKING_HOLD_BRAKE_MS;
 park::final_parking_update(dir);
 const bool accepted=fabsf(headingError)<=10.0f;
 if(!accepted)return park::final_parking_aborted()&&dc_state==DC_DISABLED;
 if(park::state!=park::FP_FIXED_SETTLE||park::segmentIndex!=0)return false;
 for(int tick=0;tick<100;++tick){
  park::final_parking_update(dir);steer(set_degree);
  if(dc_state==DC_ENABLED)return command<0&&steeringCommand==50*dir;
  hostTime+=20;
 }
 return false;
}

bool checkFixedEntryIgnoresRearEcho(int dir){
 namespace park=parking_module;
 startCapture(dir,247.5f,0);
 hostRearRange=20.0f;
 for(int tick=0;tick<100&&!park::final_parking_aborted();++tick){
  park::final_parking_update(dir);steer(set_degree);
  if(dc_state==DC_ENABLED){hostRearRange=NAN;return command<0&&park::segmentIndex==0;}
  hostTime+=20;
 }
 hostRearRange=NAN;
 return false;
}

void advanceMeasuredEntry(PositionEstimate &pose,int steering,float distance,float radiusScale){
 if(steering==0){parking_module::advanceParkingPose(pose,0,distance);return;}
 const float curvature=-1.0f/(Ackermann::getTurnRadius(steering)*radiusScale);
 const float heading=pose.heading_deg*PI/180.0f;
 const float next=heading+curvature*distance;
 pose.x_mm+=(sinf(next)-sinf(heading))/curvature;
 pose.y_mm+=(cosf(heading)-cosf(next))/curvature;
 pose.heading_deg=parking_module::wrap180(next*180.0f/PI);
}

bool checkFixedEntryLog97(){
 namespace park=parking_module;
 startCapture(-1,239.1f,0);
 park::segmentIndex=2;
 park::state=park::FP_FIXED_DRIVE;
 park::fixedStepStartHeading=50.9f;
 park::fixedTurnExtensionStartMm=NAN;
 hostPose={432.2f,-1380.2f,157.3f};
 if(park::scanCommandSafe(hostPose,-1,50,8))return false;
 park::stateStartDistance=0;
 park::stateStartMs=hostTime-1500;
 park::fixedProgressMs=hostTime;
 encoder=-67.6f;const float previousEncoder=encoder;
 hostRearRange=15.0f;
 for(int tick=0;tick<100&&park::state==park::FP_FIXED_DRIVE;++tick){
  park::final_parking_update(-1);steer(set_degree);
  if(dc_state==DC_ENABLED){
   const float travel=command*.02f;encoder+=travel;
   advanceMeasuredEntry(hostPose,steeringCommand,travel,1.22f);
  }
  hostTime+=20;
 }
 hostRearRange=NAN;
 const float extra=previousEncoder-encoder;
 if(park::state!=park::FP_FIXED_BRAKE||extra<5.0f||extra>5.8f)return false;
 for(int tick=0;tick<60&&park::state==park::FP_FIXED_BRAKE;++tick){
  park::final_parking_update(-1);hostTime+=20;
 }
 if(park::state!=park::FP_FIXED_SETTLE||park::segmentIndex!=3)return false;
 std::cout<<"LOG97 fixed step 3 and extension completed; next step=4\n";
 park::state=park::FP_VERIFY;
 hostPose.y_mm=NAN;
 for(int tick=0;tick<60&&park::state==park::FP_VERIFY;++tick){
  park::final_parking_update(-1);hostTime+=20;
 }
 if(!park::final_parking_complete()||park::final_parking_aborted()||park::finalFootprintContained())return false;
 encoder=0;stop(false);
 return true;
}

bool checkFourStrokes(int dir,bool practice){
 namespace park=parking_module;
 startCapture(dir,261.0f,0,-9.0f);
 if(practice){
  const auto measuredCapture=hostPose;
  park::final_parking_start_entry_practice(dir);
  if(!park::fixedEntryCaptureReady(hostPose)||
     fabsf(park::entryLocalPose(hostPose).x_mm-park::captureRearAxleLocalX())>0.01f)return false;
  // Place the model at the same measured normal capture, while entering
  // through the separate entry-only command.
  hostPose=measuredCapture;
  park::measuredGapMm=261.0f;
  park::captureTargetX=measuredCapture.x_mm;
 }
 truePose=hostPose;
 const int directions[]={-1,-1,-1,1};
 const int steers[]={50,0,-50,50};
 const float targets[]={47.0f,47.0f,22.5f,0.0f};
 int finished=0;
 for(int tick=0;tick<3000&&!park::final_parking_complete()&&!park::final_parking_aborted();++tick){
  const auto previous=park::state;
  const int step=park::segmentIndex;
  const bool extraReverse=step==2&&dir<0;
  const bool extensionStarted=isfinite(park::fixedTurnExtensionStartMm);
  // Real DC_HOLDING retains the final drive profile while the encoder stops.
  if(previous==park::FP_VERIFY)current_speed=35.0f;
  park::final_parking_update(dir);steer(set_degree);
  if(extraReverse&&previous==park::FP_FIXED_DRIVE&&!extensionStarted&&
     isfinite(park::fixedTurnExtensionStartMm)&&
     fabsf(park::entryLocalPose(hostPose).heading_deg-targets[step])>0.7f)return false;
  if(previous==park::FP_FIXED_DRIVE&&park::state==park::FP_FIXED_BRAKE){
   if(step!=finished++)return false;
   if(extraReverse){
    const float extra=park::distanceSince(park::stateStartDistance)-park::fixedTurnExtensionStartMm;
    if(!isfinite(extra)||extra<5.0f||extra>5.8f)return false;
   }else if(fabsf(park::entryLocalPose(hostPose).heading_deg-targets[step])>0.7f)return false;
   if(step==1&&fabsf(park::distanceSince(park::stateStartDistance)-130.0f)>1.0f)return false;
  }
  if(dc_state==DC_ENABLED){
   if(step>=4||command*directions[step]<=0||steeringCommand!=steers[step]*dir||
      !park::parkingEntryPoseSafe(hostPose,steeringCommand,0))return false;
   const float ds=command*.02f;encoder+=ds;
   advanceMeasuredEntry(hostPose,steeringCommand,ds,1.22f);
  }
  hostTime+=20;
 }
 const bool ok=park::final_parking_complete()&&park::finalFootprintContained()&&finished==4&&
  robot_logger.writes==1&&dc_state==DC_HOLDING&&set_degree==0;
 std::cout<<"FIXED FOUR STROKES dir="<<dir<<" practice="<<practice<<" "<<(ok?"PASS":"FAIL")<<"\n";
 if(!ok)std::cout<<robot_logger.lines.str();
 if(!ok)return false;
 for(int tick=0;tick<100;++tick){
  park::final_parking_update(dir);
  if(dc_state!=DC_HOLDING||robot_logger.writes!=1)return false;
 }
 return true;
}

bool checkFixedTurnSlip(int dir,int fault){
 namespace park=parking_module;
 startCapture(dir,242.0f,0);
 // Log 47 reached this pose with 81 mm of encoder travel after five seconds.
 const float localX=198.0f;
 park::localToField(localX,269.9f,36.1f,hostPose.x_mm,hostPose.y_mm,hostPose.heading_deg);
 park::state=park::FP_FIXED_DRIVE;
 park::fixedStepStartHeading=-2.4f;
 park::fixedProgress=38.0f;
 park::fixedProgressMs=5900;
 park::stateStartDistance=0;
 hostTime=6020;
 encoder=fault==1 ? -155.0f : -81.0f;
 if(fault==2)park::fixedProgressMs=5300;  // no fresh yaw
 if(fault==3)encoder=-186.0f;             // hard encoder limit
 if(fault==4)hostRearRange=20.0f;          // Echo must not change the fixed stroke.
 if(fault==5)hostTime=9520;               // hard time limit, fresh yaw
 if(fault==5)park::fixedProgressMs=9500;
 if(fault==6)park::segmentIndex=1;        // straight step retains normal limit
 if(fault==7){                            // Pose estimate must not stop the fixed stroke.
  hostPose.y_mm=-1430.0f;
 }
 park::final_parking_update(dir);
 hostRearRange=NAN;
 if(fault==2||fault==3||fault==5||fault==6)
  return park::final_parking_aborted()&&dc_state==DC_DISABLED;
 if(!park::fixedSlipReserveLogged||dc_state!=DC_ENABLED)return false;
 for(int tick=0;tick<17&&park::state==park::FP_FIXED_DRIVE;++tick){
  hostTime+=200;encoder-=1.2f;
  advanceMeasuredEntry(hostPose,50*dir,-1.2f,1.0f);
  hostPose.heading_deg=park::wrap180(park::baseHeadingDeg()+dir*(36.1f+0.65f*(tick+1)));
  park::final_parking_update(dir);
 }
 return park::state==park::FP_FIXED_BRAKE&&!park::final_parking_aborted();
}

bool checkRailFaces(){
 namespace park=parking_module;
 park::final_parking_reset();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 const float movingOuter=OBSTACLE_PARKING_NOMINAL_MOVING_INNER_FACE_X_MM-
      OBSTACLE_PARKING_LIMIT_THICKNESS_MM;
 for(float face:{movingOuter,OBSTACLE_PARKING_FIXED_INNER_FACE_X_MM}){
  for(float relativeNose:{-12.0f,7.0f}){
   const bool clear=relativeNose<0;
   const PositionEstimate entry{face+relativeNose-OBSTACLE_FINAL_PARKING_FRONT_OVERHANG_MM,
                                  OBSTACLE_PARKING_RAIL_CENTER_Y_MM,0};
   const float exitX=face+relativeNose-125.0f;
   if(park::parkingEntryPoseSafe(entry,0,0)!=clear ||
      parking_start_footprint::safe(exitX,entry.y_mm,0,0,false)!=clear)return false;
  }
 }
 return true;
}

bool checkMeasuredWallSteering(){
 namespace park=parking_module;
 for(int dir:{-1,1})for(int fieldSign:{-1,1})for(float offset:{-26.f,26.f}){
  startCapture(dir,247.5f,0);
  park::scanWallRegistered=true;park::state=park::FP_SCAN_DRIVE;
  framePeriod=100;
  const float line=park::parkingScanLineY();
  const float heading=park::baseHeadingDeg();
  // Test the log 7 shortage and the mirrored drift away from the wall.
  truePose={fieldSign<0?1050.f:-450.f,line+offset,heading};
  hostPose={truePose.x_mm,line,heading+5.f};
  for(int tick=0;tick<48;++tick){
   hostTime+=100;
   int steer=0;
   if(!park::measuredParkingWallSteering(hostPose,fieldSign,line,steer))return false;
   if(tick==0&&steer*dir*offset<=0)return false;
   const float ds=8.4f*park::motorDirectionForFieldMotion(fieldSign);
   park::advanceParkingPose(truePose,steer,ds);
   hostPose.x_mm=truePose.x_mm;hostPose.heading_deg=truePose.heading_deg+5.0f;
   encoder+=ds;
  }
  if(fabsf(truePose.y_mm-line)>8.0f)return false;
  // A short rail echo alone must never become a wall reference.
  hostWallRangeOverride=60.0f;
  hostTime+=300;
  int steering=8;
  if(park::measuredParkingWallSteering(hostPose,fieldSign,line,steering)||steering!=8)return false;
  hostWallRangeOverride=NAN;
 }
 return true;
}

bool checkCaptureRetry(int dir, bool lateralDrift){
 namespace park=parking_module;
 startCapture(dir,247.5f,lateralDrift?12.f:0.f,lateralDrift?26.f:0.f);
 park::captureRegistered=true;
 park::final_parking_bind_approach(dir<0?ParkingApproach::CwCorner:ParkingApproach::CcwCorner);
 if(!lateralDrift)hostPose.x_mm+=22.f;
 truePose=hostPose;
 if(park::fixedEntryCaptureReady(hostPose))return false;
 for(int tick=0;tick<1400&&!park::final_parking_aborted()&&park::state!=park::FP_FIXED_SETTLE;++tick){
  hostTime+=20;
  park::final_parking_update(dir);steer(set_degree);
  if(dc_state==DC_ENABLED){
   const float ds=command*.02f;encoder+=ds;
   park::advanceParkingPose(hostPose,steeringCommand,ds);
   truePose=hostPose;
   if(!park::parkingEntryPoseSafe(truePose,steeringCommand,0))return false;
  }
 }
 if(park::state!=park::FP_FIXED_SETTLE||!park::captureRetryUsed||!park::fixedEntryCaptureReady(truePose))return false;
 // If a later physical disturbance repeats the same miss, the bounded
 // retry is spent and the robot cannot enter from the bad pose.
 hostPose.x_mm+=22.f;
 park::state=park::FP_CAPTURE_BRAKE;park::stateStartMs=hostTime;stop(true);
 hostTime+=OBSTACLE_FINAL_PARKING_HOLD_BRAKE_MS;
 park::final_parking_update(dir);
 return park::final_parking_aborted()&&dc_state==DC_DISABLED;
}

void feedParkRange(float x,float y,float heading,int range){
 hostPose={x,y,heading};
 TofDiagnosticSnapshot frame;
 frame.stored_object_count=1;
 frame.objects[0].distance_mm=range;
 parking_module::processScanFrame(frame);
}

bool checkCurrentVenueMarkerTransitions(){
 namespace park=parking_module;
 startCapture(-1,247.5f,0);
 park::selectedApproach=ParkingApproach::CwAfterRed;
 park::scanFieldSign=1;
 park::cwLeftRailOffsetMm=14.f;
 park::scanPhase=0;park::classFrames=0;
 const PositionEstimate log9Aligned{-297.5f,-1193.5f,180.7f};
 if(!park::linePoseReady(log9Aligned,park::scanAlignmentLineY(log9Aligned))||
    park::scanAlignmentFarX()+OBSTACLE_FINAL_PARKING_FRONT_OVERHANG_MM>=500.f)return false;
 feedParkRange(305.f,-1169.3f,181.2f,272);
 feedParkRange(312.2f,-1169.3f,181.2f,272);
 if(park::scanPhase!=1)return false;
 feedParkRange(333.2f,-1168.8f,181.f,171);
 feedParkRange(349.f,-1168.6f,180.6f,70);
 feedParkRange(366.5f,-1168.5f,179.9f,73);
 feedParkRange(387.f,-1168.7f,179.1f,208);
 if(park::scanPhase!=2||park::classFrames!=0)return false;
 feedParkRange(404.2f,-1169.1f,178.8f,262);
 feedParkRange(416.2f,-1169.2f,179.4f,263);
 if(park::scanPhase!=3)return false;
 feedParkRange(615.5f,-1169.8f,186.6f,51);
 feedParkRange(633.3f,-1167.7f,186.7f,52);
 feedParkRange(647.4f,-1166.1f,186.2f,221);
 if(park::scanPhase!=4||park::classFrames!=0)return false;
 feedParkRange(665.5f,-1164.2f,185.8f,252);
 feedParkRange(691.4f,-1161.2f,187.3f,251);
 if(park::scanPhase!=5)return false;

 startCapture(1,247.5f,0);
 park::selectedApproach=ParkingApproach::CcwAfterMiddleGreen;
 park::scanFieldSign=-1;park::scanPhase=0;
 feedParkRange(699.5f,-1211.f,1.f,246);
 feedParkRange(679.2f,-1211.f,359.2f,242);
 if(park::scanPhase!=1)return false;
 feedParkRange(412.4f,-1184.5f,356.4f,96);
 feedParkRange(393.3f,-1183.2f,356.1f,64);
 feedParkRange(370.8f,-1181.9f,356.9f,176);
 if(park::scanPhase!=2)return false;
 feedParkRange(359.2f,-1181.3f,357.f,253);
 feedParkRange(345.1f,-1180.5f,356.6f,258);
 if(park::scanPhase!=3)return false;
 feedParkRange(133.2f,-1179.3f,358.4f,47);
 feedParkRange(111.3f,-1178.6f,358.3f,58);
 feedParkRange(88.3f,-1178.1f,359.1f,240);
 feedParkRange(63.9f,-1177.7f,358.7f,251);
 feedParkRange(45.5f,-1177.3f,358.9f,251);
 if(park::scanPhase!=5)return false;

 startCapture(1,247.5f,0);
 park::scanFieldSign=1;park::outerSensor=TOF_RIGHT;
 park::scanPhase=4;park::classFrames=0;
 park::measuredFixedInsideX=434.7f;park::measuredMovingInsideX=182.6f;
 feedParkRange(426.6f,-1213.8f,356.4f,54);
 feedParkRange(434.1f,-1214.3f,356.5f,243);
 feedParkRange(436.f,-1214.3f,356.6f,243);
 if(park::scanPhase!=5||!park::applyScanLocalization()||
    park::measuredFixedInsideX>429.f||park::measuredFixedInsideX<417.f||
    fabsf(park::captureTargetX-503.f)>0.1f)return false;
 std::cout<<"NEW VENUE CW AND CCW WALL RETURN / CCW TWO RAIL FACES PASS\n";
 return true;
}

bool checkReverseScanRetryAtFirstRailLimit(){
 namespace park=parking_module;
 startCapture(1,247.5f,0);
 park::selectedApproach=ParkingApproach::CcwAfterMiddleGreen;
 park::scanFieldSign=-1;park::scanPhase=2;park::state=park::FP_SCAN_DRIVE;
 park::scanWallRegistered=park::scanLineEstablished=park::scanArmed=true;
 park::stateStartDistance=0.f;park::leadingMarkerDistance=-100.f;
 park::stateStartMs=hostTime;
 encoder=-445.f;hostPose=truePose={90.f,park::parkingScanLineY(),0.f};
 park::final_parking_update(1);
 if(park::state!=park::FP_SCAN_BRAKE || park::final_parking_aborted())return false;
 hostTime+=OBSTACLE_FINAL_PARKING_HOLD_BRAKE_MS;
 park::final_parking_update(1);
 const bool ok=park::state==park::FP_SCAN_ALIGN_DRIVE && park::scanGeometryRetries==1 &&
    park::scanFieldSign==-1 && park::scanAlignSign==1;
 std::cout<<"NEW VENUE REVERSE SEARCH BRAKE AND CHECKED RESCAN "<<(ok?"PASS":"FAIL")<<"\n";
 return ok;
}

bool checkCwLocalScanFromLog9(unsigned long cadence){
 namespace park=parking_module;
 startCapture(-1,247.5f,0);
 for(int id:{0,6,11,16,19,22}){
  seats[id].confirmed=true;
  seats[id].red=id!=6&&id!=19;
 }
 park::selectedApproach=ParkingApproach::CwAfterRed;
 park::scanFieldSign=1;park::scanPhase=0;
 park::cwLeftRailOffsetMm=14.f;
 park::scanWallRegistered=true;
 park::state=park::FP_APPROACH_BRAKE;
 hostPose={-297.5f,-1193.5f,180.7f};
 // Exercise the same arrival with a longitudinal pose error and a smaller
 // wall-reference error. Sensor samples thereafter come from the field model.
 truePose={hostPose.x_mm-100.f,hostPose.y_mm+6.f,hostPose.heading_deg};
 framePeriod=cadence;
 for(int tick=0;tick<1500 && !park::final_parking_aborted()&&park::state!=park::FP_FIXED_SETTLE;++tick){
  park::final_parking_update(-1);steer(set_degree);
  if(dc_state==DC_ENABLED){
   const float ds=command*.02f;encoder+=ds;
   park::advanceParkingPose(hostPose,steeringCommand,ds);
   park::advanceParkingPose(truePose,steeringCommand,ds);
   if(!park::parkingEntryPoseSafe(truePose,steeringCommand,0))return false;
  }
  if(truePose.x_mm<-405.f)return false;
  hostTime+=20;
 }
 if(park::state!=park::FP_FIXED_SETTLE){std::cout<<robot_logger.lines.str();return false;}
 const float rearX=truePose.x_mm-OBSTACLE_FINAL_PARKING_REAR_OVERHANG_MM*cosf(truePose.heading_deg*PI/180.f);
 return fabsf(rearX-OBSTACLE_PARKING_NOMINAL_MOVING_INNER_FACE_X_MM)<=10.f;
}

bool checkFirstRailRecovery(int log){
 namespace park=parking_module;
 const int dir=log==43 ? 1 : -1;
 startCapture(dir,247.5f,0);
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 for(int id : (log==37 ? std::initializer_list<int>{0,7,11,15,18,23}
          : log==40 ? std::initializer_list<int>{0,11,17,18,23}
                    : std::initializer_list<int>{1,5,7,11,14,18})){
  seats[id].confirmed=seats[id].injected=true;
  seats[id].red=id==18 || (log==37 && id==7) ||
      (log==43 && (id==1||id==7||id==11));
 }
 park::selectedApproach=dir>0 ? ParkingApproach::CcwCorner : ParkingApproach::CwAfterRed;
 park::scanFieldSign=1;
 park::scanWallRegistered=true;
 park::scanPhase=dir>0 ? 2 : 0;
 park::state=dir>0 ? park::FP_SCAN_DRIVE : park::FP_APPROACH_BRAKE;
 hostPose=truePose=log==37 ? PositionEstimate{-272.7f,-1078.7f,180.4f}
     : log==40 ? PositionEstimate{-259.1f,-1083.3f,179.6f}
               : PositionEstimate{140.5f,-1221.9f,353.1f};
 if(dir>0 && !park::beginScanClearanceRecovery())return false;
 for(int i=0;i<600 && !park::aborted;++i){
  park::final_parking_update(dir);
  if(park::state==park::FP_SCAN_DRIVE){
   return park::scanClearanceRetryUsed && park::scanPhase==0 &&
       park::scanRecoveryReady(hostPose) && !park::beginScanClearanceRecovery();
  }
  if(command){
   const float ds=command*.020f;
   if(!park::parkingEntryPoseSafe(truePose,steeringCommand,0))return false;
   park::advanceParkingPose(hostPose,steeringCommand,ds);
   park::advanceParkingPose(truePose,steeringCommand,ds);
   encoder+=ds;
  }
  hostTime+=20;
 }
 return false;
}

int main(){int total=0,bad=0,captured=0,safeRejected=0;
 float maxRearError=0,maxLateralError=0,maxHeadingError=0;
 if constexpr(OBSTACLE_PARKING_LIMIT_THICKNESS_MM==32.0f){
  if(!checkCurrentVenueMarkerTransitions()){std::cout<<"NEW VENUE MARKER TRANSITIONS FAIL\n";return 1;}
  if(!checkReverseScanRetryAtFirstRailLimit())return 1;
  for(unsigned long cadence:{30UL,100UL}){
   if(!checkCwLocalScanFromLog9(cadence)){std::cout<<"NEW VENUE LOCAL CW SCAN FAIL "<<cadence<<"\n";return 1;}
  }
  std::cout<<"NEW VENUE LOCAL CW SCAN PASS AT 30 AND 100 MS\n";
  for(int log:{37,40,43}){
   if(!checkFirstRailRecovery(log)){
    std::cout<<"NEW VENUE FIRST RAIL RECOVERY FAIL "<<log<<"\n"<<robot_logger.lines.str();
    return 1;
   }
  }
  std::cout<<"NEW VENUE FIRST RAIL RECOVERY PASS (CW 37/40, CCW 43)\n";
 }
 if(!checkRailFaces()){std::cout<<"RAIL FACES FAIL\n";return 1;}
 std::cout<<"RAIL FACES PASS\n";
 if(!checkMeasuredWallSteering()){std::cout<<"MEASURED WALL STEERING FAIL\n";return 1;}
 std::cout<<"MEASURED WALL STEERING PASS\n";
 for(int dir:{-1,1})for(bool lateralDrift:{false,true}){
  if(!checkCaptureRetry(dir,lateralDrift)){
   std::cout<<"CAPTURE RETRY FAIL "<<dir<<"/"<<lateralDrift<<"\n"<<robot_logger.lines.str();return 1;
  }
 }
 std::cout<<"CAPTURE RETRY PASS CW/CCW, overshoot and off-line heading\n";
 for(int dir:{-1,1})for(int fault=0;fault<8;++fault)if(!checkFixedTurnSlip(dir,fault)){
  ++bad;std::cout<<"FIXED TURN SLIP FAIL "<<dir<<"/"<<fault<<"\n"<<robot_logger.lines.str();
 }
 std::cout<<"FIXED TURN SLIP 16 checks, failed "<<bad<<"\n";
 // Registration must not accept a single piece, wrong gap, or excessive
 // correction simply because the longitudinal allowance is now larger.
 for(int fault=0;fault<5;++fault){
  routeTurnSign=-1;hostPose={300,-1205.4f,180};
  parking_module::outerSensor=TOF_LEFT;
  parking_module::scanPhase=fault==1?4:5;
  parking_module::measuredFixedInsideX=fault==3?OBSTACLE_PARKING_FIXED_INNER_FACE_X_MM-251.0f:300.f;
  parking_module::measuredMovingInsideX=parking_module::measuredFixedInsideX-
      OBSTACLE_FINAL_PARKING_GAP_MM+(fault==2?20.f:0.f);
  parking_module::latestWallPose=hostPose;
  parking_module::latestWallRange=parking_module::expectedOuterWallRange(TOF_LEFT,hostPose)+(fault==4?26.f:0.f);
  bool ok=parking_module::applyScanLocalization();
  if(ok!=(fault==0)||(fault==0&&fabsf(hostPose.x_mm-OBSTACLE_PARKING_FIXED_INNER_FACE_X_MM)>.01f))return 1;
 }
 std::cout<<"REGISTRATION 5 FAILED 0\n";
 // The saved samples below were measured on the 20 mm field.
 if constexpr(OBSTACLE_PARKING_LIMIT_THICKNESS_MM==20.0f){
  if(!checkMixedStoppedWallLog23())return 1;
  if(!checkCcwRailApproachLog28()||!checkRollingWallLog40()||!checkEarlyCwWallRegistration()||
     !checkRollingWallTrimLog62()||!checkCwWallTrimLog90()||!checkCwCornerEntryLogs91And92())return 1;
  if(!checkCwRailCaptureLog67()||!checkCloseCwWallLog70()||!checkCwLeftWallLogs95And96()||
     !checkCwLeftApproachLog97()||!checkFixedEntryLog97()||
     !checkLoggedCapture(-1)||!checkLoggedCapture(1))return 1;
 }

 for(int dir:{-1,1}){
  for(float yaw:{-11.0f,-10.0f,0.0f,10.0f,11.0f})
   if(!checkCaptureTolerance(dir,yaw))return 1;
  if(!checkFixedEntryIgnoresRearEcho(dir)||!checkFourStrokes(dir,false)||!checkFourStrokes(dir,true))return 1;
 }
 const int configs[11][3]={{0,0,0},{1,0,0},{2,0,0},{0,1,0},{0,2,0},{0,0,1},{0,0,2},{1,0,1},{1,0,2},{2,0,1},{2,0,2}};
 for(unsigned long period:{30UL,100UL})for(int dir:{-1,1})for(int layout=0;layout<11;++layout)for(float poseBias:{-40.f,0.f,40.f})for(float xBias:{-180.f,0.f,180.f}){
  framePeriod=period;
  routeTurnSign=dir;resetState();baseline();for(auto &s:seats)s.confirmed=s.injected=false;
  for(int st=0;st<3;++st){int i=2*st+(dir>0),c=configs[layout][st];seats[i].confirmed=seats[i].injected=c;seats[i].red=c==2;}
  learned();joinSameColourStraightEnds(livePath,true);roundKnownCornerPairs(livePath,true);buildOptimizedPath();
  int index=3;for(int i=0;i<pathLength;++i)if(baselinePath[i].distanceMm>=corners[3].pathEndMm && finalCornerVehicleClear(PositionEstimate{optimizedPath[i].x,optimizedPath[i].y,connectorRouteHeading(optimizedPath,i)})){index=i;break;}
  hostPose.x_mm=optimizedPath[index].x;hostPose.y_mm=optimizedPath[index].y;hostPose.heading_deg=connectorRouteHeading(optimizedPath,index);
  truePose=hostPose;hostPose.y_mm+=poseBias;
  parking_module::final_parking_reset();hostTime=0;encoder=0;stop(true);robot_logger.lines.str("");robot_logger.lines.clear();robot_logger.writes=0;
  bool frozenServo=false,physicalCollision=false,xBiasInjected=false;
  for(int step=0;step<20000&&parking_module::state!=parking_module::FP_FIXED_SETTLE&&
      !parking_module::final_parking_aborted();++step){
   if(!xBiasInjected&&parking_module::state==parking_module::FP_SCAN_SETTLE){hostPose.x_mm+=xBias;xBiasInjected=true;}
   parking_module::final_parking_update(dir);
   steer(set_degree); // Service the servo write as drive_loop does.
   if(dc_state==DC_ENABLED){
    if(servo_disabled&&steeringCommand!=0)frozenServo=true;
    if(!parking_module::parkingEntryPoseSafe(truePose,servo_disabled?0:steeringCommand)){
     if(!physicalCollision)std::cout<<"COLLISION state/segment/true/estimated/margin="<<int(parking_module::state)<<"/"<<int(parking_module::segmentIndex)<<"/"<<truePose.x_mm<<"/"<<truePose.y_mm<<"/"<<truePose.heading_deg<<"/"<<hostPose.x_mm<<"/"<<hostPose.y_mm<<"/"<<3.0f<<"\n";
     physicalCollision=true;}
    float ds=command*.02f;encoder+=ds;
    parking_module::advanceParkingPose(hostPose,servo_disabled?0:steeringCommand,ds);
    parking_module::advanceParkingPose(truePose,servo_disabled?0:steeringCommand,ds);
   }
   hostTime+=20;
  }
  namespace park=parking_module;
  const float heading=truePose.heading_deg*PI/180.0f;
  const float rearX=truePose.x_mm-OBSTACLE_FINAL_PARKING_REAR_OVERHANG_MM*cosf(heading);
  const float entryFace=dir>0?OBSTACLE_PARKING_FIXED_INNER_FACE_X_MM:
   OBSTACLE_PARKING_NOMINAL_MOVING_INNER_FACE_X_MM;
  const float rearError=fabsf(rearX-entryFace);
  const float lateralError=fabsf(truePose.y_mm-park::parkingScanLineY());
  const float headingError=fabsf(park::wrap180(truePose.heading_deg-park::baseHeadingDeg()));
  bool completedSafely=park::state==park::FP_FIXED_SETTLE&&
   park::fixedEntryCaptureReady(hostPose)&&!frozenServo&&!physicalCollision&&robot_logger.writes==0&&
   rearError<=10.f&&lateralError<=10.f&&headingError<=5.f;
  if(completedSafely){
   maxRearError=fmaxf(maxRearError,rearError);
   maxLateralError=fmaxf(maxLateralError,lateralError);
   maxHeadingError=fmaxf(maxHeadingError,headingError);
  }
  bool rejectedSafely=xBias!=0&&parking_module::final_parking_aborted()&&!frozenServo&&!physicalCollision&&dc_state!=DC_ENABLED;
  captured+=completedSafely;safeRejected+=rejectedSafely;
  bool ok=completedSafely||rejectedSafely;
  ++total;if(!ok){++bad;std::cout<<"SEQUENCE FAIL "<<dir<<" "<<layout<<" period "<<period<<" bias "<<poseBias<<" xbias "<<xBias<<" collision "<<physicalCollision<<" capture_ready "<<parking_module::fixedEntryCaptureReady(hostPose)<<" frozen "<<frozenServo<<" true_xyh="<<truePose.x_mm<<"/"<<truePose.y_mm<<"/"<<truePose.heading_deg<<" estimated="<<hostPose.x_mm<<"/"<<hostPose.y_mm<<"/"<<hostPose.heading_deg<<"\n"<<robot_logger.lines.str();}
 }
 std::cout<<"FINAL SEQUENCE measured-model rear/y/yaw max "<<maxRearError<<"/"<<maxLateralError<<"/"<<maxHeadingError<<"\n";
 std::cout<<"FINAL SEQUENCE "<<total<<" CAPTURED "<<captured<<" SAFE_REJECTED "<<safeRejected<<" FAILED "<<bad<<"\n";return bad?1:0;
}
'''
    if '--quick' in sys.argv:
        fixture=fixture.replace('  framePeriod=period;',
            '  if(xBias!=0 || !((dir==-1&&layout==2&&poseBias==-40&&period==30)||(dir==1&&layout==3&&poseBias==40&&period==30)||(dir==-1&&layout==3&&poseBias==40&&period==100)))continue;\n  framePeriod=period;')
    if '--slow-cw' in sys.argv:
        fixture=fixture.replace('  framePeriod=period;',
            '  if(dir!=-1||period!=100||layout!=0||poseBias!=0||xBias!=0)continue;\n  framePeriod=period;')
    destination=ROOT/'local_workspace'/('final-parking-sequence-quick' if '--quick' in sys.argv else 'final-parking-sequence');destination.mkdir(exist_ok=True)
    cpp=destination/'check.cpp';exe=destination/'check.exe';cpp.write_text(fixture)
    subprocess.run([shutil.which('g++'),'-std=c++17','-O2','-I',str(ROOT/'include'),'-I',str(ROOT/'local_workspace/later-laps'),str(cpp),'-o',str(exe)],check=True)
    r=subprocess.run([str(exe)],capture_output=True,text=True);(destination/'output.txt').write_text(r.stdout)
    print('\n'.join(line for line in r.stdout.splitlines() if line.startswith(('NEW VENUE','RAIL FACES','MEASURED WALL STEERING','CAPTURE RETRY','REGISTRATION','LOG23','LOG28','LOG40','LOG62','LOG67','LOG70','LOG90','LOG91/92','LOG95/96','LOG97','LOGGED CAPTURE','FIXED FOUR STROKES','FIXED TURN SLIP','COLLISION','SEQUENCE FAIL','FINAL SEQUENCE'))))
    raise SystemExit(r.returncode)

if __name__=='__main__':main()
