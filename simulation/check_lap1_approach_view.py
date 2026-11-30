"""Check actual lap1 aiming and replay archived view/avoidance geometry.

No image acceptance or hardware motion. A replay checks the current controller
at old estimated poses; it does not recreate the old camera or complete drive.
"""
import json
import re
import shutil
import subprocess
from pathlib import Path

from analyze_lap1_last20 import analyze, EVIDENCE
from check_connector_servo_resume import block
from check_later_laps import later_lap_fixture

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'local_workspace/lap1-last20'


def fixture_source():
    source = (ROOT / 'src/obstacle_path.cpp').read_text()
    fixture = later_lap_fixture().split('int main()')[0]
    fixture = fixture.replace('anchor.heading_deg=180;',
                              'anchor.heading_deg=routeTurnSign<0?180:0;')
    fixture = fixture.replace('struct Discovery {bool observedClear=false;};',
                              'struct Discovery {bool observedClear=false;bool seatObservedClear[2]={};};')
    fixture += r'''
#include "obstacle_blob_validation.h"
using DiscoveryStation=Discovery;
Blob raw{};const Blob *getLargestObstacle(){return &raw;}
bool obstacle_blob_valid_for_acquisition(const Blob *b){return obstacle_blob_shape_valid(b);}
float obstacle_camera_bearing_deg(const Blob *b){return atanf((164.4f-b->centerX)/248.9f)*180/PI;}
struct Observation{bool productionValid=false;ColorType color=ColorType::NONE;
 int seatId=-1;float rangeMm=0,bearingDeg=0;}lastDiscoveryObservation;
int discoveryScanStation=-1,discoveryScanSide=-1,lastConfirmedSeatIndex=-1;
int surpriseSeatIndex=-1;
bool extremeAdjacentReleasePending=false;
bool earlyMiddleViewActive[OBSTACLE_SEAT_COUNT]={};
float lastDiscoveryTargetNudgeDeg=0;unsigned long clockMs=1000,lastDiscoveryNudgeUpdateMs=0;
unsigned long millis(){return clockMs;}
bool discoveryAimCommandSafe(const PositionEstimate&,int);
'''
    for signature in ('bool completingExtremeAdjacentPair(', 'bool traversingInjectedAvoidance(',
                      'bool cornerViewSeatMayBeOccupied(', 'bool cornerViewRetreatSafe(',
                      'bool cornerViewSweepSafe(', 'bool discoveryAimCommandSafe(',
                      'bool discoveryRouteSectionSafe(', 'bool shapeCwDiscoveryReturnCorner(',
                      'void shapeCcwDiscoveryAfterTallSign(', 'void shapeCcwDiscoveryReturnCorner(',
                      'bool earlyMiddleViewEligible(', 'bool earlyMiddleViewPathSafe(',
                      'void rebuildLivePath()', 'void rebuildDiscoveryPath()',
                      'void seatCameraGeometry(', 'void applyDiscoveryTargetNudge(',
                      'bool earlyDiscoveryAimCommandSafe(',
                      'void applyLap1DiscoveryAim('):
        fixture += block(source, source.rindex(signature)) + '\n'
    return fixture


def main():
    fixture = fixture_source()
    fixture += r'''
void clean(int dir){routeTurnSign=dir;resetState();baseline();
 for(auto &s:seats)s.confirmed=s.injected=false;
 for(auto &d:discoveryStations){d.observedClear=true;d.seatObservedClear[0]=d.seatObservedClear[1]=true;}
 lastDiscoveryTargetNudgeDeg=0;lastDiscoveryNudgeUpdateMs=clockMs;
 raw={};lastDiscoveryObservation={};}
struct ReturnCheck{
 float wall=1e9f,red=1e9f,green=1e9f,countersteer=0,approachAngle=0,yAt680=NAN;
 bool finished=false;
};
ReturnCheck checkReturn(PositionEstimate p={-1031.9f,-175.0f,266.17f}){
 ReturnCheck result;
 const bool cw=routeTurnSign<0;
 progressIndex=nearestPathIndex(livePath,p.x_mm,p.y_mm,0,pathLength);
 for(int step=0;step<1000;++step){
  progressIndex=nearestPathIndex(livePath,p.x_mm,p.y_mm,progressIndex,OBSTACLE_PATH_PROGRESS_WINDOW);
  ObstacleClearanceSample red{},green{};
  if(!calculateClearanceAtPose(seats[cw?2:23],p.x_mm,p.y_mm,p.heading_deg,red) ||
     !calculateClearanceAtPose(seats[1],p.x_mm,p.y_mm,p.heading_deg,green))return result;
  result.wall=fminf(result.wall,red.wallMm);
  result.red=fminf(result.red,red.pillarMm);result.green=fminf(result.green,green.pillarMm);
  if(cw && p.x_mm<=680 && !isfinite(result.yAt680))result.yAt680=p.y_mm;
  if(cw && p.x_mm>=100 && p.x_mm<=300)
   result.approachAngle=fmaxf(result.approachAngle,fabsf(wrap180(p.heading_deg-180)));
  if(cw ? p.x_mm<=-115 : p.x_mm>=-115){
   result.finished=!cw || p.y_mm>seats[2].y;
   return result;
  }
  float look=firstLapLookahead(livePath[progressIndex].speedMmS);
  if(nearCorner(baselinePath[progressIndex].distanceMm))look*=OBSTACLE_LOOKAHEAD_CORNER_SCALE;
  const auto target=findLookahead(livePath,p,look);
  const float dx=target.x-p.x_mm,dy=target.y-p.y_mm,h=p.heading_deg*PI/180;
  const float k=2*(-dx*sinf(h)+dy*cosf(h))/fmaxf(1,dx*dx+dy*dy);
  const int servo=static_cast<int>(clampFloat(pursuitServoForCurvature(k),
    -OBSTACLE_MAX_PURSUIT_STEERING_DEG,OBSTACLE_MAX_PURSUIT_STEERING_DEG));
  if(p.x_mm>=-800 && p.x_mm<=-390)result.countersteer=fmaxf(result.countersteer,servo);
  const float applied=pursuitCurvatureForServo(servo),next=h+applied*2;
  if(fabsf(applied)>1e-6f){
   p.x_mm+=(sinf(next)-sinf(h))/applied;p.y_mm+=(cosf(h)-cosf(next))/applied;
  }else{p.x_mm+=2*cosf(h);p.y_mm+=2*sinf(h);}
  p.heading_deg=next*180/PI;
 }
 return result;
}
bool checkCwThirdCornerView(float entryY){
 clean(-1);
 for(int i:{2,10,12}){
  seats[i].confirmed=seats[i].injected=true;seats[i].red=i!=10;
 }
 for(int i:{9,10,11})discoveryStations[i]={};
 rebuildDiscoveryPath();
 PositionEstimate p{-1.3f,entryY,15.5f};
 progressIndex=nearestPathIndex(livePath,p.x_mm,p.y_mm,0,pathLength);
 float firstView=0,visibleTravel=0,minClearance=1000;
 for(int step=0;step<600;++step){
  progressIndex=nearestPathIndex(livePath,p.x_mm,p.y_mm,progressIndex,OBSTACLE_PATH_PROGRESS_WINDOW);
  const float progress=baselinePath[progressIndex].distanceMm;
  if(cyclicDistanceForward(progress,seats[18].pathDistanceMm)<=335){
   std::cout<<"LOG90 CW corner view: first range="<<firstView<<" visible travel="<<visibleTravel
            <<" minimum clearance="<<minClearance<<" mm\n";
   return firstView>=300 && visibleTravel>=65 && minClearance>=55;
  }
  float bearing,range;
  seatCameraGeometry(18,p,bearing,range);
  if(range>=230 && range<=450 && fabsf(bearing)<=24){
   if(firstView==0)firstView=range;
   visibleTravel+=2;
  }
  for(int seat:{18,19}){
   ObstacleClearanceSample sample{};
   if(!calculateClearanceAtPose(seats[seat],p.x_mm,p.y_mm,p.heading_deg,sample))return false;
   minClearance=fminf(minClearance,fminf(sample.wallMm,sample.pillarMm));
  }
  float look=firstLapLookahead(livePath[progressIndex].speedMmS);
  if(nearCorner(progress))look*=OBSTACLE_LOOKAHEAD_CORNER_SCALE;
  auto target=findLookahead(livePath,p,look);clockMs+=20;
  applyLap1DiscoveryAim(target,p);
  const float dx=target.x-p.x_mm,dy=target.y-p.y_mm,h=p.heading_deg*PI/180;
  const float k=2*(-dx*sinf(h)+dy*cosf(h))/fmaxf(1,dx*dx+dy*dy);
  const int servo=static_cast<int>(clampFloat(pursuitServoForCurvature(k),
    -OBSTACLE_MAX_PURSUIT_STEERING_DEG,OBSTACLE_MAX_PURSUIT_STEERING_DEG));
  const float applied=pursuitCurvatureForServo(servo),next=h+applied*2;
  if(fabsf(applied)>1e-6f){
   p.x_mm+=(sinf(next)-sinf(h))/applied;p.y_mm+=(cosf(h)-cosf(next))/applied;
  }else{p.x_mm+=2*cosf(h);p.y_mm+=2*sinf(h);}
  p.heading_deg=next*180/PI;
 }
 return false;
}

bool checkTallReturn(){
 clean(1);
 for(int i:{5,9,14,19}){
  seats[i].confirmed=seats[i].injected=true;seats[i].red=i!=9;
 }
 seats[19].modifiedSign=true;seats[19].heightMm=150;
 discoveryStations[11]={};
 const auto tall=nearestPathIndex(baselinePath,seats[19].x,seats[19].y,0,pathLength);
 rebuildLivePath();const auto oldExit=livePath[tall+3];
 rebuildDiscoveryPath();
 if(fabsf(livePath[tall+3].x-livePath[tall].x)>1 ||
    fabsf(livePath[tall+3].x-oldExit.x)<20 ||
    fabsf(livePath[tall+10].x-baselinePath[tall+10].x)>1)return false;
 seats[23].confirmed=seats[23].injected=seats[23].red=true;
 seats[1].confirmed=true;seats[1].red=false;
 rebuildDiscoveryPath();
 const auto green=nearestPathIndex(baselinePath,seats[1].x,seats[1].y,0,pathLength);
 const auto storedOnly=livePath[green];
 seats[1].injected=true;
 rebuildLivePath();const auto old=checkReturn();
 rebuildDiscoveryPath();const auto corrected=checkReturn();
 if(fabsf(storedOnly.y-livePath[green].y)<80)return false;
 std::cout<<"LOG38 modeled wall/red/green mm, countersteer deg old="
  <<old.wall<<"/"<<old.red<<"/"<<old.green<<"/"<<old.countersteer
  <<" corrected="<<corrected.wall<<"/"<<corrected.red<<"/"<<corrected.green
  <<"/"<<corrected.countersteer<<"\n";
 return old.finished && corrected.finished && corrected.wall>=120 &&
  corrected.red>=55 && corrected.green>=74 && corrected.countersteer<=old.countersteer-5;
}
bool checkCwRedReturn(bool log85){
 clean(-1);
 for(int i:{2,6,10,11,12,17,18}){
  if(log85 ? i==6 || i==11 || i==17 : i==10)continue;
  seats[i].confirmed=seats[i].injected=true;
  seats[i].red=i!=10 && i!=11 && i!=17;
 }
 for(auto &station:discoveryStations)station={};
 discoveryStations[0]={true,{true,true}};
 if(log85){
  discoveryStations[3]={true,{true,true}};
  discoveryStations[4]={true,{true,true}};
  discoveryStations[8]={true,{true,true}};
 }
 rebuildLivePath();
 if(shapeCwDiscoveryReturnCorner(livePath))return false;
 lapCountingArmed=true;
 if(shapeCwDiscoveryReturnCorner(livePath))return false;
 if(log85){
  const PositionEstimate scan{890.5f,24.3f,296.8f};
  progressIndex=nearestPathIndex(livePath,scan.x_mm,scan.y_mm,0,pathLength);
  for(int frame=0;frame<12;++frame){
   clockMs+=50;
   auto target=findLookahead(livePath,scan,230);
   applyLap1DiscoveryAim(target,scan);
  }
  if(discoveryScanStation!=11 || discoveryScanSide!=-2 ||
     lastDiscoveryTargetNudgeDeg >= -5.0f || lastDiscoveryTargetNudgeDeg < -22.01f)
   return false;
  std::cout<<"LOG85 aims for both final slots, target adjustment deg="
           <<lastDiscoveryTargetNudgeDeg<<"\n";
 }
 discoveryStations[11]={true,{true,true}};
 const PositionEstimate entries[]={{920.2f,-293.3f,275.9f},{942.0f,-139.5f,273.5f},
     {925.5f,-303.9f,277.0f},{892.7f,-383.1f,276.2f},{908.5f,-300.1f,280.4f}};
 const char *labels[]={"LOG79","LOG80","LOG85","LOG87","LOG88"};
 for(int i=log85?2:0;i<(log85?5:2);++i){
  const auto &entry=entries[i];
  rebuildLivePath();const auto previous=checkReturn(entry);
  rebuildDiscoveryPath();const auto corrected=checkReturn(entry);
  std::cout<<labels[i]<<" modeled CW wall/red mm, inward angle old="
   <<previous.wall<<"/"<<previous.red<<"/"<<previous.approachAngle<<" corrected="
   <<corrected.wall<<"/"<<corrected.red<<"/"<<corrected.approachAngle
   <<", y at x680="<<corrected.yAt680<<"\n";
  if(!corrected.finished || corrected.wall<100 || corrected.red<45 ||
     corrected.approachAngle>10 || corrected.approachAngle>previous.approachAngle-15 ||
     !isfinite(corrected.yAt680) || corrected.yAt680>-810.0f)
   return false;
 }
 lapBoundaryPending=true;
 return completePendingLap() && completedLaps==1 && optimizedBuilt;
}
int main(){int tests=0;
 for(int dir:{-1,1})for(float distance:{850.f,800.f,700.f,650.f,600.f})
 for(float lateral:{-160.f,0.f,160.f})for(float angle:{-10.f,0.f,10.f})for(int mode:{0,1,2}){
  clean(dir);const int station=4;auto &d=discoveryStations[station];d.observedClear=false;
  d.seatObservedClear[0]=mode==2;d.seatObservedClear[1]=mode==1;
  const auto center=interpolateBaseline(seats[8].pathDistanceMm);
  const float h=center.headingDeg*PI/180;
  PositionEstimate p{center.x-distance*cosf(h)-lateral*sinf(h),
    center.y-distance*sinf(h)+lateral*cosf(h),center.headingDeg+angle};
  progressIndex=nearestPathIndex(baselinePath,p.x_mm,p.y_mm,0,pathLength);
  float a,b,range;seatCameraGeometry(8,p,a,range);seatCameraGeometry(9,p,b,range);
  float aim=mode==1?a:mode==2?b:wrap180(a+.5f*wrap180(b-a));
  float allowed=mode?OBSTACLE_LOOK_SINGLE_SEAT_BEARING_DEG:fmaxf(0,
    OBSTACLE_CAMERA_HORIZONTAL_FOV_DEG*OBSTACLE_DISCOVERY_FOV_FRACTION-
    OBSTACLE_LOOK_FOV_MARGIN_DEG-.5f*fabsf(wrap180(b-a)));
  PathPoint target{};target.x=p.x_mm+250*cosf(p.heading_deg*PI/180);
  target.y=p.y_mm+250*sinf(p.heading_deg*PI/180);
  for(int frame=0;frame<8;++frame){clockMs+=50;auto t=target;applyDiscoveryTargetNudge(t,p);}
  const float forward=cyclicDistanceForward(baselinePath[progressIndex].distanceMm,seats[8].pathDistanceMm);
  if(forward<840 && fabsf(aim)>allowed+.1f &&
     (discoveryScanStation!=station || lastDiscoveryTargetNudgeDeg*aim<=0))return 1;
  ++tests;
 }
 std::cout<<"POLICY "<<tests<<" early distances/directions/row states PASS\n";
 for(int dir:{-1,1})for(int side:{0,1}){
  clean(dir);discoveryStations[5]={};
  const auto center=interpolateBaseline(seats[10].pathDistanceMm);
  const float h=center.headingDeg*PI/180;
  for(float distance:{780.f,880.f}){
   const float lateral=side==0?120.0f:-120.0f;
   PositionEstimate p{center.x-distance*cosf(h)-lateral*sinf(h),
                      center.y-distance*sinf(h)+lateral*cosf(h),center.headingDeg};
   progressIndex=nearestPathIndex(baselinePath,p.x_mm,p.y_mm,0,pathLength);
   seats[10+side].lastVoteMs=clockMs;lastDiscoveryTargetNudgeDeg=0;
   // At the nearer progress after the first sign, the bypass still owns steering.
   const int previous=6+side;
   seats[previous].confirmed=seats[previous].injected=true;
   float bearing,range;seatCameraGeometry(10+side,p,bearing,range);
   PathPoint target{p.x_mm+230*cosf(h),p.y_mm+230*sinf(h)};
   for(int frame=0;frame<5;++frame){clockMs+=40;auto t=target;applyLap1DiscoveryAim(t,p);}
   if(distance==880.f && (!traversingInjectedAvoidance(baselinePath[progressIndex].distanceMm) ||
      lastDiscoveryTargetNudgeDeg!=0))return 3;
   if(distance==780.f && (lastDiscoveryTargetNudgeDeg*bearing<=0 ||
      fabsf(lastDiscoveryTargetNudgeDeg)>15.01f))return 4;
  }
 }
 std::cout<<"PENDING CANDIDATE AIM PASS: both rows/directions, protected bypass retained\n";
 for(float y:{910.0f,932.4f,955.0f})if(!checkCwThirdCornerView(y))return 7;
 if(!checkTallReturn())return 5;
 if(!checkCwRedReturn(false) || !checkCwRedReturn(true))return 6;
 int id,dir,station,mask[24],clear[24];float x,y,h,expected0,expected1;
 while(std::cin>>id>>dir>>station>>x>>y>>h>>expected0>>expected1){
  clean(dir);for(int &v:mask)std::cin>>v;for(int &v:clear)std::cin>>v;
  for(int i=0;i<24;++i){seats[i].confirmed=seats[i].injected=mask[i]!=0;seats[i].red=mask[i]==2;
   discoveryStations[i/2].seatObservedClear[i%2]=clear[i];}
  for(int i=0;i<12;++i)discoveryStations[i].observedClear=clear[2*i]&&clear[2*i+1];
  learned();PositionEstimate p{x,y,h};
  progressIndex=nearestPathIndex(livePath,x,y,0,pathLength);
  float a,b,ra,rb;seatCameraGeometry(station*2,p,a,ra);seatCameraGeometry(station*2+1,p,b,rb);
  if(fabsf(wrap180(a-expected0))>.15f || fabsf(wrap180(b-expected1))>.15f)return 2;
  bool protectedPass=traversingInjectedAvoidance(baselinePath[progressIndex].distanceMm);
  auto target=findLookahead(livePath,p,firstLapLookahead(100));clockMs+=50;
  applyDiscoveryTargetNudge(target,p);
  std::cout<<"POSE "<<id<<" "<<protectedPass<<" "<<discoveryScanStation<<" "
   <<lastDiscoveryTargetNudgeDeg<<" "<<a<<" "<<b<<" "<<ra<<" "<<rb<<"\n";
 }
}
'''
    index = (EVIDENCE / 'README.md').read_text(encoding='utf-8')
    paths = sorted((p for p in EVIDENCE.glob('*.txt') if re.search(r'log_(\d+)', p.name)),
                   key=lambda p: int(re.search(r'log_(\d+)', p.name)[1]))[-20:]
    # The log counter restarted. Include the new physical batch, whose
    # lower numbers otherwise fall outside the historical numeric selection.
    paths.extend(p for p in (
        EVIDENCE/'20261120_log_8_cw.txt',
        EVIDENCE/'20261120_log_9_cw.txt',
        EVIDENCE/'20261120_log_10_ccw.txt',
        EVIDENCE/'20261120_log_38_ccw.txt',
        *(p for p in EVIDENCE.glob('20261120_log_1[1-8]_*.txt')),
    ) if p.is_file() and p not in paths)
    samples, inputs = [], []
    for path in paths:
        report = analyze(path, index)
        by_line = {r['line']: r for r in report['traces']}
        mask, clear = [0]*24, [0]*24
        for number, line in enumerate(path.read_text(errors='replace').splitlines(), 1):
            if '[PATH] Live avoidance injected seat=' in line:
                seat = int(re.search(r'seat=(\d+)', line)[1])
                mask[seat] = 2 if 'color=RED' in line else 1
            if '[SEAT CLEAR]' in line:
                clear[int(re.search(r'seat=(\d+)', line)[1])] = 1
            row = by_line.get(number)
            if not row:
                continue
            sid = len(samples)
            samples.append(dict(file=path.name, line=number, trace=row))
            inputs.append(' '.join(map(str, [sid, 1 if '_ccw' in path.name else -1,
                row['station'], *row['pose'], row['seats'][0][0], row['seats'][1][0], *mask, *clear])))
    OUT.mkdir(parents=True, exist_ok=True)
    cpp, exe = OUT/'approach.cpp', OUT/'approach.exe'
    cpp.write_text(fixture)
    subprocess.run([shutil.which('g++'), '-std=c++17', '-O2', '-I', str(ROOT/'include'),
                    '-I', str(ROOT/'simulation/host'), str(cpp), '-o', str(exe)], check=True)
    run = subprocess.run([str(exe)], input='\n'.join(inputs)+'\n', text=True, capture_output=True)
    (OUT/'approach_output.txt').write_text(run.stdout+run.stderr)
    for line in run.stdout.splitlines():
        if not line.startswith('POSE '):
            print(line)
            continue
        _, sid, protected, target, nudge, a, b, ra, rb = line.split()
        samples[int(sid)]['current_replay'] = dict(protected_pass=bool(int(protected)),
            aim_station=int(target), first_tick_nudge=float(nudge),
            bearings=list(map(float, (a, b))), ranges=list(map(float, (ra, rb))))
    (OUT/'approach_report.json').write_text(json.dumps(samples, indent=2)+'\n')
    print('ARCHIVED GEOMETRY', sum('current_replay' in r for r in samples), '/', len(samples),
          'replayed; result', run.returncode)
    raise SystemExit(run.returncode)


if __name__ == '__main__':
    main()
