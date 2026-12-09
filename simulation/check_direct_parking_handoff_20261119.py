"""Production incremental park preparation, end-lap speed and rolling gate.
Known learned maps/CAD; no real servo, camera or tyre acceptance.
"""
from check_final_parking_sequence import fixture_source
from check_connector_servo_resume import block
from check_returned_603_and_parking_practice import run
from pathlib import Path
path=Path('src/obstacle_path.cpp').read_text()
s=fixture_source()+'\nbool rollingFinishAllowed=false;\nbool obstacle_path_parking_handoff_pose(PositionEstimate &,float *distanceMm=nullptr);\n'
s=s.replace('uint32_t micros(){return 0;}',
            'uint32_t clockUs=1,checkCostUs=0; uint32_t micros(){clockUs+=checkCostUs;return clockUs;}')
for fn in ('bool obstacle_path_parking_handoff_pose(', 'void obstacle_path_allow_rolling_finish(',
           'bool obstacle_path_record_parking_finish(', 'ParkingApproach obstacle_path_parking_approach(',
           'bool parkingCanUseWallArc(', 'float parkingWallArcEnd(', 'bool obstacle_path_parking_corner_window(',
           'float parkingFinishSpeed('):
    s+=block(path,path.index(fn))+'\n'
oc=Path('src/obstacle.cpp').read_text()
finish=block(path,path.index('    if (finished)',path.index('void obstacle_path_update(')))
start=oc.index('    const int8_t parkingTurnSign = OBSTACLE_PARKING_EXIT_ENABLED')
end=oc.index('    if (OBSTACLE_FIRST_LAP_TEST_ENABLED)',start)
s+='''
bool oc_complete=false,oc_lap_finish_braking=false;unsigned long oc_lap_finish_brake_ms=0;int oc_parking_exit_steering=-50;bool newCameraFrame=false;
bool obstacle_path_complete(){return finished;}
uint8_t obstacle_path_lap(){return completedLaps;}
void obstacle_path_update(bool){finished=true;
'''+finish+'}\n'
s+='void dispatchHandoff(){using namespace parking_module;\n'+oc[start:end]+'}\n'
s+=r'''
using namespace parking_module;
bool checkWallRoute(int dir, int startSeat, unsigned long cadence,
                    bool rollingLeft=false,bool missEarlyArc=false,
                    bool lastOuterRed=false,int approachBias=0,int returnedLastRed=0)
{
 ::routeTurnSign=dir;resetState();baseline();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 if(startSeat>=0){
  auto &seat=seats[startSeat];seat.confirmed=seat.injected=true;seat.red=dir<0;
 }
 if(lastOuterRed){
  const int otherLayout[]={2,9,12,16,19,23};
  const int log23Layout[]={0,11,16,18,returnedLastRed,-1};
  for(int i:returnedLastRed ? log23Layout : otherLayout){
   if(i<0)continue;
   seats[i].confirmed=seats[i].injected=true;
   seats[i].red=returnedLastRed ? i==18||i==returnedLastRed : i!=9&&i!=12;
  }
 }
 learned();joinSameColourStraightEnds(livePath,true);roundKnownCornerPairs(livePath,true);
 if(!buildOptimizedPath())return false;
 ::completedLaps=2;lapCountingArmed=true;
 final_parking_reset();framePeriod=cadence;hostTime=1000;encoder=0;
 const auto expected=dir<0 ?
    (startSeat<0&&!lastOuterRed ? ParkingApproach::CwCorner : ParkingApproach::CwAfterRed) :
    (startSeat<0 ? ParkingApproach::CcwCorner :
       startSeat<2 ? ParkingApproach::CcwAfterFirstGreen : ParkingApproach::CcwAfterMiddleGreen);
 if(obstacle_path_parking_approach()!=expected)return false;
 final_parking_bind_approach(expected);
 final_parking_bind_approach(ParkingApproach::CwCorner);
 if(selectedApproach!=expected)return false;
 for(int tick=0;tick<100;++tick)prepareRollingScanCorridor(dir);
 robot_logger.lines.str("");robot_logger.lines.clear();
 hostGyroHealthy=true;oc_complete=oc_lap_finish_braking=false;
 oc_parking_exit_steering=dir>0?-50:50;
 const bool expectLeft=dir<0&&(startSeat>=0||lastOuterRed);
 const bool middleGreen=dir>0&&startSeat>=2;
 const bool staged=(expectLeft&&!rollingLeft)||middleGreen;
 if(staged){
  if(!obstacle_path_parking_handoff_pose(hostPose,nullptr))return false;
  if(middleGreen){
   for(::progressIndex=0;::progressIndex<pathLength;++::progressIndex){
    const auto &p=optimizedPath[::progressIndex];
    bool arc=false;
    if(obstacle_path_parking_corner_window({p.x,p.y,p.headingDeg},arc))return false;
   }
  }
  if(!obstacle_path_record_parking_finish(hostPose))return false;
  truePose=hostPose;stop(true);
 }else{
  bool eligible=false,arc=false;
  for(::progressIndex=0;::progressIndex<pathLength;++::progressIndex){
   const auto &p=optimizedPath[::progressIndex];
   hostPose=truePose={p.x,p.y,connectorRouteHeading(optimizedPath,::progressIndex)};
   if(lastOuterRed){
    hostPose.x_mm+=10*approachBias;
    hostPose.heading_deg+=2*approachBias;
    truePose=hostPose;
   }
   if(!obstacle_path_parking_corner_window(hostPose,arc))continue;
   if(missEarlyArc&&arc&&(dir>0||
      baselinePath[::progressIndex].distanceMm<=corners[3].pathStartMm+245.f))continue;
   if(missEarlyArc&&parkingFinishSpeed(520,hostPose)>205.01f)return false;
   stop(false);set_speed(150);
   if(missEarlyArc){ // A speed-only rejection must leave the next tick free.
    measured_speed=246;
    if(final_parking_try_corner_approach(dir,arc))return false;
    measured_speed=150;hostTime+=20;
   }
   if(lastOuterRed){
    if(arc||!finalCornerVehicleClear(hostPose))return false;
    checkCostUs=92;
   }
   const bool accepted=final_parking_try_corner_approach(dir,arc);
   checkCostUs=0;
   if(accepted){
    eligible=true;break;
   }
   hostTime+=200;
  }
  if(!eligible||arc!=(startSeat<0&&!expectLeft&&(!missEarlyArc||dir<0))||::completedLaps!=2)return false;
 }
 bool left=false,scanned=false;
 for(int tick=0;tick<2000;++tick){
  if(staged)final_parking_update(dir);
  else dispatchHandoff();
  left|=state==FP_LEFT_TO_WALL;
  if(state==FP_SCAN_DRIVE){
   if(scanFieldSign!=(expectLeft?1:middleGreen?-1:dir))return false;
   const float rearReach=OBSTACLE_FINAL_PARKING_REAR_OVERHANG_MM+OBSTACLE_PILLAR_MOVEMENT_RADIUS_MM;
   if(dir<0&&startSeat==1&&command<0&&truePose.x_mm+rearReach>=seats[1].x&&
      fabsf(truePose.y_mm-parkingScanLineY())>5.0f)return false;
   scanned|=command*(expectLeft||middleGreen ? -1 : 1)>0;
  }
  if(state==FP_FIXED_SETTLE)return left==expectLeft&&scanned&&::completedLaps==3;
  if(final_parking_aborted())return false;
  if(dc_state==DC_ENABLED){
   float remaining=fabsf(command*.02f);
   while(remaining>0.001f){
    const float ds=(command<0?-1.f:1.f)*fminf(1.f,remaining);
    remaining-=fabsf(ds);encoder+=ds;
    advanceParkingPose(hostPose,steeringCommand,ds);
    advanceParkingPose(truePose,steeringCommand,ds);
    if(!parkingEntryPoseSafe(truePose,steeringCommand,0))return false;
   }
  }
  hostTime+=20;
 }
 return false;
}

bool checkVenueStoppedApproach(bool correctedColours,unsigned long cadence){
 ::routeTurnSign=1;resetState();baseline();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 for(int id:{1,5,7,11,12,17,22}){
  seats[id].confirmed=seats[id].injected=true;
  seats[id].red=id==12||id==17||id==22||(correctedColours&&id==5);
 }
 seats[19].confirmed=seats[19].injected=correctedColours;
 seats[19].red=correctedColours;
 learned();joinSameColourStraightEnds(livePath,true);roundKnownCornerPairs(livePath,true);
 if(!buildOptimizedPath())return false;
 ::completedLaps=3;lapCountingArmed=true;
 final_parking_reset();framePeriod=cadence;hostTime=103074;encoder=21677;
 hostPose=truePose={-191.3f,-704.3f,357.5f};
 hostGyroHealthy=true;stop(true);
 final_parking_bind_approach(ParkingApproach::CcwAfterFirstGreen);
 bool checkedRightSide=false;
 for(int tick=0;tick<2100&&!final_parking_aborted()&&state!=FP_FIXED_SETTLE;++tick){
  final_parking_update(1);steer(set_degree);
  checkedRightSide|=state==FP_SCAN_DRIVE&&scanFieldSign==-1;
  if(dc_state==DC_ENABLED){
   float remaining=fabsf(command*.02f);
   while(remaining>.001f){
    const float ds=copysignf(fminf(1.f,remaining),command);
    remaining-=fabsf(ds);encoder+=ds;
    advanceParkingPose(hostPose,steeringCommand,ds);
    advanceParkingPose(truePose,steeringCommand,ds);
    if(!parkingEntryPoseSafe(truePose,steeringCommand,0))return false;
   }
  }
  hostTime+=20;
 }
 return checkedRightSide&&state==FP_FIXED_SETTLE;
}

bool checkVenueCwApproach(bool rolling,unsigned long cadence){
 ::routeTurnSign=-1;resetState();baseline();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 for(int id:{0,4,6,10,17,22}){
  seats[id].confirmed=seats[id].injected=true;
  seats[id].red=id==10||id==17||id==22;
 }
 learned();joinSameColourStraightEnds(livePath,true);roundKnownCornerPairs(livePath,true);
 if(!buildOptimizedPath())return false;
 ::completedLaps=rolling?2:3;lapCountingArmed=true;
 final_parking_reset();framePeriod=cadence;hostTime=130103;encoder=22406.4f;
 hostGyroHealthy=true;
 final_parking_bind_approach(ParkingApproach::CwCorner);
 prepareRollingScanCorridor(-1);
 if(rolling){
  bool accepted=false;
  for(PositionEstimate pose:{PositionEstimate{663.8f,-593.6f,270.2f},
      {665.6f,-638.5f,274.6f},{672.1f,-691.5f,278.9f},
      {689.3f,-791.6f,279.2f},{696.1f,-843.2f,275.2f}}){
   hostPose=truePose=pose;stop(false);set_speed(205);hostTime+=200;
   if(final_parking_try_corner_approach(-1,true)){accepted=cornerNeedsScanLead;break;}
  }
  if(!accepted)return false;
  final_parking_notify_lap_finish(true);
 }else{
  hostPose=truePose={189.3f,-1102.2f,170.9f};stop(true);
 }
 bool scanned=false;
 for(int tick=0;tick<2100&&!final_parking_aborted()&&state!=FP_FIXED_SETTLE;++tick){
  final_parking_update(-1);steer(set_degree);
  scanned|=state==FP_SCAN_DRIVE&&scanFieldSign==(rolling?-1:1);
  if(dc_state==DC_ENABLED){
   float remaining=fabsf(command*.02f);
   while(remaining>.001f){
    const float ds=copysignf(fminf(1.f,remaining),command);
    remaining-=fabsf(ds);encoder+=ds;
    advanceParkingPose(hostPose,steeringCommand,ds);
    advanceParkingPose(truePose,steeringCommand,ds);
    if(!parkingEntryPoseSafe(truePose,steeringCommand,0))return false;
   }
  }
  hostTime+=20;
 }
 return scanned&&state==FP_FIXED_SETTLE;
}

bool checkCwInnerCornerLog13(unsigned long cadence,float wallBias){
 ::routeTurnSign=-1;resetState();baseline();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 for(int id:{0,7,11,17,18,22}){
  seats[id].confirmed=seats[id].injected=true;
  seats[id].red=id>=17;
 }
 learned();joinSameColourStraightEnds(livePath,true);roundKnownCornerPairs(livePath,true);
 if(!buildOptimizedPath())return false;
 ::completedLaps=2;lapCountingArmed=true;
 final_parking_reset();framePeriod=cadence;hostTime=1000;encoder=21620.4f;
 hostGyroHealthy=true;robot_logger.lines.str("");robot_logger.lines.clear();
 final_parking_bind_approach(ParkingApproach::CwCorner);
 prepareRollingScanCorridor(-1);
 hostPose={680.4f,-626.5f,269.4f};truePose=hostPose;truePose.y_mm+=wallBias;
 stop(false);set_speed(205);
 if(!final_parking_try_corner_approach(-1,true)||!cornerNeedsScanLead)return false;
 final_parking_notify_lap_finish(true);
 for(int tick=0;tick<1600 && !final_parking_aborted() && state!=FP_FIXED_SETTLE;++tick){
  final_parking_update(-1);steer(set_degree);
  if(dc_state==DC_ENABLED){
   float remaining=fabsf(command*.02f);
   while(remaining>.001f){
    const float ds=copysignf(fminf(remaining,1.f),command);remaining-=fabsf(ds);encoder+=ds;
    advanceParkingPose(hostPose,steeringCommand,ds);
    advanceParkingPose(truePose,steeringCommand,ds);
    if(!parkingEntryPoseSafe(truePose,steeringCommand,3.f))return false;
   }
  }
  hostTime+=20;
 }
 const float rearX=truePose.x_mm-OBSTACLE_FINAL_PARKING_REAR_OVERHANG_MM*cosf(truePose.heading_deg*PI/180.f);
 return state==FP_FIXED_SETTLE && fabsf(rearX-OBSTACLE_PARKING_NOMINAL_MOVING_INNER_FACE_X_MM)<=12.f;
}

bool checkCwLeftReverseLog18(unsigned long cadence,bool rolling){
 ::routeTurnSign=-1;resetState();baseline();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 for(int id:{0,9,15,18,22}){
  seats[id].confirmed=seats[id].injected=true;
  seats[id].red=id==0||id==9||id==18;
 }
 learned();joinSameColourStraightEnds(livePath,true);roundKnownCornerPairs(livePath,true);
 if(!buildOptimizedPath())return false;
 final_parking_reset();framePeriod=cadence;hostTime=1000;encoder=23777.9f;
 hostGyroHealthy=true;robot_logger.lines.str("");robot_logger.lines.clear();
 final_parking_bind_approach(ParkingApproach::CwAfterRed);
 prepareRollingScanCorridor(-1);
 if(rolling){
  hostPose={175.5f,-883.1f,224.3f};truePose=hostPose;truePose.y_mm-=47.5f;
  stop(false);set_speed(150);
  if(!final_parking_try_corner_approach(-1,false)||cwLeftForwardOffsetMm<=0.f)return false;
  final_parking_notify_lap_finish(true);
 }else{
  hostPose=truePose={-280.7f,-1240.8f,180.3f};stop(true);
  parking_module::routeTurnSign=-1;outerSensor=TOF_LEFT;
  scanFieldSign=1;scanWallRegistered=true;cwLeftRailOffsetMm=14.f;
  state=FP_APPROACH_BRAKE;
 }
 bool reverseAligned=false,continuedScan=false;
 for(int tick=0;tick<1700 && !final_parking_aborted() && state!=FP_FIXED_SETTLE;++tick){
  final_parking_update(-1);steer(set_degree);
  reverseAligned|=state==FP_CW_LEFT_REVERSE_MERGE&&command<0;
  continuedScan|=state==FP_SCAN_DRIVE&&command<0;
  if(dc_state==DC_ENABLED){
   if(reverseAligned&&!continuedScan&&command>0)return false;
   float remaining=fabsf(command*.02f);
   while(remaining>.001f){
    const float ds=copysignf(fminf(remaining,1.f),command);remaining-=fabsf(ds);encoder+=ds;
    advanceParkingPose(hostPose,steeringCommand,ds);
    advanceParkingPose(truePose,steeringCommand,ds);
    if(!parkingEntryPoseSafe(truePose,steeringCommand,3.f))return false;
    if(rolling&&state==FP_LEFT_TO_WALL&&truePose.y_mm<parkingScanLineY()-8.f)return false;
   }
  }
  hostTime+=20;
 }
 const float rearX=truePose.x_mm-OBSTACLE_FINAL_PARKING_REAR_OVERHANG_MM*cosf(truePose.heading_deg*PI/180.f);
 return (rolling||reverseAligned) && continuedScan && state==FP_FIXED_SETTLE &&
    fabsf(rearX-OBSTACLE_PARKING_NOMINAL_MOVING_INNER_FACE_X_MM)<=12.f;
}

int main(){int total=0,prepared=0,rolling=0,bad=0,directCw=0,directCcw=0;
 for(unsigned long cadence:{30UL,100UL})for(bool rollingLeft:{false,true}){
  if(!checkCwLeftReverseLog18(cadence,rollingLeft)){
   std::cout<<"VENUE LOG18 CW reverse merge FAIL "<<cadence<<"/"<<rollingLeft<<"\n"<<robot_logger.lines.str();return 1;
  }
 }
 std::cout<<"VENUE LOG18 CW reverse merge at both cadences, rolling and stopped PASS\n";
 for(unsigned long cadence:{30UL,100UL})for(float bias:{0.f,-27.3f}){
  if(!checkCwInnerCornerLog13(cadence,bias)){
   std::cout<<"VENUE LOG13 CW inner corner FAIL "<<cadence<<"/"<<bias<<"\n"<<robot_logger.lines.str();return 1;
  }
 }
 std::cout<<"VENUE LOG13 CW inner corner at both cadences and wall offsets PASS\n";
 for(bool rolling:{false,true})for(unsigned long cadence:{30UL,100UL}){
  robot_logger.lines.str("");robot_logger.lines.clear();
  if(!checkVenueCwApproach(rolling,cadence)){
   std::cout<<"VENUE LOG6 CW approach FAIL "<<rolling<<"/"<<cadence<<"\n"<<robot_logger.lines.str();
   return 10;
  }
 }
 std::cout<<"VENUE LOG6 CW approach PASS at both sensor cadences in rolling and stopped cases\n";
 for(bool correctedColours:{false,true})for(unsigned long cadence:{30UL,100UL}){
  robot_logger.lines.str("");robot_logger.lines.clear();
  if(!checkVenueStoppedApproach(correctedColours,cadence)){
   std::cout<<"VENUE LOG2 stopped CCW retry FAIL "<<correctedColours<<"/"<<cadence<<"\n"<<robot_logger.lines.str();
   return 9;
  }
 }
 std::cout<<"VENUE LOG2 stopped CCW retry PASS at both sensor cadences on both maps\n";
 if(fabsf(parkingScanLineY()-OBSTACLE_FINAL_PARKING_STRAIGHT_WIDTH_MM*.5f-
          OBSTACLE_SOUTH_OUTER_WALL_Y_MM-230.f)>.01f)return 1;
 for(int dir:{-1,1}){
  parking_module::routeTurnSign=dir;
  if(fabsf(parkingScanStartX()-(dir<0?923.f:835.f))>.01f)return 1;
  for(auto &s:seats)s.confirmed=false;
  const float y=parkingScanLineY();
  for(float margin:{3.f,5.f}){
   if(!straightWallScanClear(-1350.f,923.f,y,margin))return 1;
   for(float x=-1350.;x<=923.;x+=3.f)for(float dy:{-4.f,4.f})
    if(!parkingEntryPoseSafe(PositionEstimate{x,y+dy,baseHeadingDeg()},0,margin))return 1;
  }
  seats[0].confirmed=true;seats[0].x=251.f;seats[0].y=y;
  if(straightWallScanClear(-300.f,580.f,y,3.f))return 1;
  seats[0].confirmed=false;
  if(straightWallScanClear(-300.f,580.f,y-30.f,3.f))return 1;
 }
 std::cout<<"PARALLEL WALL SCAN checked continuous corridor and obstructed cases\n";
 for(int dir:{-1,1})for(int layout:{0,1,2})for(int incoming=0;incoming<4;++incoming){
  ::routeTurnSign=dir;resetState();baseline();for(auto &s:seats)s.confirmed=s.injected=false;
  if(layout==1)for(int i:{int(dir>0),4+int(dir>0)}){seats[i].confirmed=seats[i].injected=true;seats[i].red=false;}
  if(layout==2){int i=2+int(dir>0);seats[i].confirmed=seats[i].injected=true;seats[i].red=true;}
  int last=22+incoming/2;seats[last].confirmed=seats[last].injected=true;seats[last].red=incoming%2;
  learned();joinSameColourStraightEnds(livePath,true);roundKnownCornerPairs(livePath,true);
  if(!buildOptimizedPath()){++bad;continue;}
  PositionEstimate arrival;float distance=0;if(!obstacle_path_parking_handoff_pose(arrival,&distance)){++bad;continue;}
  final_parking_reset();hostPose=truePose=arrival;hostTime=1000;encoder=0;hostGyroHealthy=true;
  stop(false);servo_disabled=false;set_speed(150);set_steering(0);
  for(int tick=0;tick<10000&&!approachPreparation.ready&&!approachPreparation.failed;++tick)
   final_parking_prepare_approach(dir,arrival);
  ++total;
  if(dc_state!=DC_ENABLED||command!=150||state!=FP_IDLE||steeringCommand!=0){++bad;continue;}
  bool ready=approachPreparation.ready;prepared+=ready;
  if(ready&&approachDirectScan){if(dir<0)++directCw;else ++directCcw;}
  ::progressIndex=nearestPathIndex(baselinePath,arrival.x_mm,arrival.y_mm,0,pathLength);
  for(int lap:{0,1}){::completedLaps=lap;if(parkingFinishSpeed(520,arrival)!=520)++bad;}
  ::completedLaps=2;if(parkingFinishSpeed(520,arrival)>150.01f){++bad;continue;}
  if(ready){
   PositionEstimate outside=arrival;outside.x_mm+=41;
   if(final_parking_rolling_ready(outside)){++bad;continue;}
   current_speed=measured_speed=200;
   if(final_parking_rolling_ready(arrival)){++bad;continue;}
   current_speed=measured_speed=150;
   hostGyroHealthy=false;if(final_parking_rolling_ready(arrival)){++bad;continue;}hostGyroHealthy=true;
   dc_state=DC_HOLDING;if(final_parking_rolling_ready(arrival)){++bad;continue;}dc_state=DC_ENABLED;
   measured_speed=-1;if(final_parking_rolling_ready(arrival)){++bad;continue;}measured_speed=150;
   bool started=final_parking_start_rolling(dir);
   if(started!=(dir>0)|| (started&&(dc_state!=DC_ENABLED||
       (state!=FP_APPROACH_LANE&&state!=FP_APPROACH_OUTER)))){++bad;continue;}
   rolling+=started;
   oc_complete=oc_lap_finish_braking=false;oc_parking_exit_steering=dir>0?-50:50;
   ::finished=false;
   if(started){
    // Exercise the real outer dispatcher again: an active rolling parking
    // controller must not receive the ordinary finish brake on tick2.
    dispatchHandoff();hostTime+=10;dispatchHandoff();
    if(oc_lap_finish_braking||dc_state!=DC_ENABLED||command<=0){++bad;continue;}
    bool collision=false,scan=false;
    for(int tick=0;tick<2500&&!final_parking_aborted();++tick){
     dispatchHandoff();
     if(state==FP_SCAN_DRIVE){scan=true;break;}
     if(dc_state==DC_ENABLED){float remaining=fabsf(command*.02f);while(remaining>0.001f){
      const float ds=(command<0?-1.f:1.f)*fminf(1.f,remaining);remaining-=fabsf(ds);encoder+=ds;
      advanceParkingPose(hostPose,steeringCommand,ds);truePose=hostPose;
      if(!parkingEntryPoseSafe(truePose,steeringCommand,0))collision=true;
     }}hostTime+=20;
    }
    if(!scan||collision||hostPose.x_mm<750.0f-.1f){++bad;continue;}
    if(hostPose.x_mm<parkingScanStartX()-.1f &&
       !ccwReverseWallAlignmentSafe(hostPose)){++bad;continue;}
   }else{
    dispatchHandoff();
    if(!oc_lap_finish_braking||dc_state!=DC_HOLDING){++bad;continue;}
   }
  }
  std::cout<<"DIRECT HANDOFF dir/layout/incoming/prepared="<<dir<<"/"<<layout<<"/"<<incoming<<"/"<<ready<<"\n";
 }
 // CW with an isolated GREEN before the last corner and RED on the start
 // straight. Its new forward connector must not replace the parking guide
 // that the robot tracks in reverse from the handoff.
 ::routeTurnSign=-1;resetState();baseline();
 for(auto &s:seats)s.confirmed=s.injected=false;
 for(int i:{0,4,7,10,15,20}){
  seats[i].confirmed=seats[i].injected=true;
  seats[i].red=i!=4 && i!=20;
 }
 learned();joinSameColourStraightEnds(livePath,true);
 PositionEstimate cwArrival;
 if(!buildOptimizedPath() || !obstacle_path_parking_handoff_pose(cwArrival,nullptr))return 2;
 final_parking_reset();hostPose=truePose=cwArrival;hostTime=1000;
 encoder=0;hostGyroHealthy=true;
 stop(false);servo_disabled=false;set_speed(150);set_steering(0);
 for(int tick=0;tick<10000&&!approachPreparation.ready&&!approachPreparation.failed;++tick)
  final_parking_prepare_approach(-1,cwArrival);
 if(!approachPreparation.ready)return 3;
 std::cout<<"DIRECT HANDOFF isolated CW GREEN reverse guide PASS\n";
 std::cout<<"DIRECT HANDOFF total/prepared/rolling/failed="<<total<<"/"<<prepared<<"/"<<rolling<<"/"<<bad<<"\n";
 std::cout<<"DIRECT SCAN LINE CW/CCW="<<directCw<<"/"<<directCcw<<"\n";
 int wallRoutes=0;
 for(int dir:{-1,1})for(int seat:{-1,dir<0?1:0})for(unsigned long cadence:{30UL,100UL}){
  if(checkWallRoute(dir,seat,cadence))++wallRoutes;
  else {++bad;std::cout<<"WALL ROUTE FAIL "<<dir<<"/"<<seat<<"/"<<cadence<<"\n"<<robot_logger.lines.str();}
 }
 std::cout<<"TWO-SIDED WALL ROUTE "<<wallRoutes<<"/8 reached the fixed entry\n";
 for(unsigned long cadence:{30UL,100UL}){
  if(!checkWallRoute(-1,0,cadence,true)){
   ++bad;std::cout<<"CW ROLLING LEFT FAIL "<<cadence<<"\n";
  }
  if(!checkWallRoute(-1,1,cadence,true)){
   ++bad;std::cout<<"CW ROLLING LEFT OUTER RED 230 MM FAIL "<<cadence<<"\n";
  }
  if(!checkWallRoute(1,-1,cadence,false,true)){
   ++bad;std::cout<<"CCW LATE MERGE/IMMEDIATE SPEED RETRY FAIL "<<cadence<<"\n";
  }
  if(!checkWallRoute(-1,-1,cadence,false,true)){
   ++bad;std::cout<<"CW SAME SIDE LATE MERGE FAIL "<<cadence<<"\n";
  }
  if(!checkWallRoute(1,1,cadence)){
   ++bad;std::cout<<"CCW FIRST GREEN ALTERNATE ROW FAIL "<<cadence<<"\n";
  }
  for(int seat:{2,3})if(!checkWallRoute(1,seat,cadence)){
   ++bad;std::cout<<"CCW MIDDLE GREEN FAIL "<<seat<<"/"<<cadence<<"\n"<<robot_logger.lines.str();
  }
  for(int bias:{-1,0,1})if(!checkWallRoute(-1,-1,cadence,true,false,true,bias)){
   ++bad;std::cout<<"CW LAST OUTER RED PASS AND REVERSE FAIL "<<cadence<<"/"<<bias<<"\n";
  }
  for(int lastRed:{22,23})if(!checkWallRoute(-1,-1,cadence,true,false,true,0,lastRed)){
   ++bad;std::cout<<"VENUE LOG23 CW pass and reverse FAIL "<<cadence<<"/"<<lastRed<<"\n"<<robot_logger.lines.str();
  }
 }
 if(!bad)std::cout<<"CW last RED: ten rolling pass-and-reverse approaches in the two rows\n";
 if(!bad)std::cout<<"All five parking approaches passed, including both CCW GREEN rows and the rolling retry\n";
 ::routeTurnSign=-1;resetState();baseline();final_parking_reset();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 seats[1].confirmed=seats[1].red=true;
 parking_module::routeTurnSign=-1;scanFieldSign=1;
 const float lineY=parkingScanLineY(), redX=seats[1].x;
 if(!parkingEntryPoseSafe({redX,lineY+1.0f,180.0f},0,3.0f) ||
     parkingEntryPoseSafe({redX,lineY+6.0f,180.0f},0,3.0f))return 7;
 if(!straightWallScanClear(-1350.0f,580.0f,lineY,3.0f,-1,true))return 8;
 final_parking_bind_approach(ParkingApproach::CwAfterRed);
 prepareRollingScanCorridor(-1);
 if(!rollingScanProof.complete || rollingScanProof.fromX!=-1350.0f ||
    !checkedWallScan({-170.0f,lineY,180.0f},1))return 8;
 seats[1].y-=2.0f;
 final_parking_reset();
 parking_module::routeTurnSign=-1;scanFieldSign=1;
 final_parking_bind_approach(ParkingApproach::CwAfterRed);
 prepareRollingScanCorridor(-1);
 if(rollingScanProof.fromX!=rollingScanProof.toX ||
    checkedWallScan({-170.0f,lineY,180.0f},1))return 8;
 std::cout<<"CW 230 mm prepared scan certificate and blocked-sign control PASS\n";
 std::cout<<"CW outer RED: 230 mm rolling and stopped scan, physical 3 mm reserve checked\n";
 ::routeTurnSign=-1;resetState();baseline();
 for(auto &seat:seats)seat.confirmed=seat.injected=false;
 for(int id:{0,8,13,16,22}){seats[id].confirmed=seats[id].injected=true;seats[id].red=id<=13;}
 learned();if(!buildOptimizedPath())return 5;
 ::completedLaps=2;lapCountingArmed=true;
 final_parking_reset();hostTime=1000;hostPose=truePose={172.8f,-883.4f,221.5f};
 final_parking_bind_approach(obstacle_path_parking_approach());
 ::progressIndex=nearestPathIndex(optimizedPath,hostPose.x_mm,hostPose.y_mm,0,pathLength);
 stop(false);set_speed(155);
 checkCostUs=92;
 bool wallArc=true;
 if(!obstacle_path_parking_corner_window(hostPose,wallArc)||wallArc||
    !final_parking_try_corner_approach(-1,wallArc)||state!=FP_LEFT_TO_WALL)return 6;
 std::cout<<"CW LOG55 rolling left checked at the recorded arrival\n";
 return bad || prepared<16 || rolling<8 || !directCw || !directCcw ? 1:0;
}
'''
run('direct-parking-handoff',s)
