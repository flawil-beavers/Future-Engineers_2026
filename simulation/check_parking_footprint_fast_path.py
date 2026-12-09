"""Compare optimized parking check with exhaustive SAT at identical polygons."""
from pathlib import Path
import shutil,subprocess
ROOT=Path(__file__).resolve().parents[1]
p=ROOT/'local_workspace/fix_528_530';p.mkdir(parents=True,exist_ok=True)
code=r'''
#include <cstdint>
#include <iostream>
constexpr int A0=0,A1=1,A2=2;
constexpr float PI=3.14159265358979323846f;
#include "parking_start_footprint.h"
using namespace parking_start_footprint;
bool exhaustive(float x,float y,float h,int sign,bool behind,float margin,bool ahead,float fixedReserve){
 if(!isfinite(x)||!isfinite(y)||!isfinite(h))return false;
 Quad bodies[6];robotQuads(x,y,h,sign,margin,bodies);
 const float halfT=OBSTACLE_PARKING_LIMIT_THICKNESS_MM/2;
 const float halfD=OBSTACLE_PARKING_WIDTH_MM/2;
 const float center=OBSTACLE_PARKING_NOMINAL_MOVING_INNER_FACE_X_MM-halfT;
 const float positionReserve=OBSTACLE_PARKING_MOVING_RAIL_POSITION_RESERVE_MM;
 Quad fixed=rectangle(OBSTACLE_PARKING_FIXED_DOTTED_LINE_X_MM-halfT,
     OBSTACLE_PARKING_RAIL_CENTER_Y_MM,halfT+fixedReserve,halfD,0);
 Quad moved[2]={rectangle(center-positionReserve,OBSTACLE_PARKING_RAIL_CENTER_Y_MM,halfT+RAIL_FACE_RESERVE_MM,halfD,0),
                rectangle(center+positionReserve,OBSTACLE_PARKING_RAIL_CENTER_Y_MM,halfT+RAIL_FACE_RESERVE_MM,halfD,0)};
 for(auto &q:bodies){for(auto &pt:q.p)
  if(pt.y<=OBSTACLE_SOUTH_OUTER_WALL_Y_MM+RAIL_FACE_RESERVE_MM||
     (behind&&pt.x>=OBSTACLE_PARKING_FIXED_DOTTED_LINE_X_MM)||(ahead&&pt.x<=0))return false;
  if(overlaps(q,fixed)||overlaps(q,moved[0])||overlaps(q,moved[1]))return false;
 }return true;
}
int main(){int n=0,bad=0;
 for(float x=100;x<=600;x+=25)for(float y=-1450;y<=-1100;y+=25)
 for(float h=-15;h<=180;h+=15)for(int sign:{-1,0,1})for(bool ccw:{false,true})for(float margin:{0.f,5.f}){
  for(float fixedReserve:{3.f,RAIL_FACE_RESERVE_MM}){
   ++n;if(safe(x,y,h,sign,!ccw,margin,ccw,125,40,100,125,0,fixedReserve)!=
          exhaustive(x,y,h,sign,!ccw,margin,ccw,fixedReserve))++bad;
  }
 }
 // Returned starts: the new reference permits80mm more reverse here. The
 // deeper historical pose must retain a higher X instead of hitting pink.
 if constexpr(OBSTACLE_PARKING_LIMIT_THICKNESS_MM==20.0f){
 for(auto sample:{std::pair<float,float>{-1163.6f,357.4f},
                  {-1174.9f,359.1f},{-1187.6f,359.4f}}){
  float x=ccwObservationEntryX(sample.first,sample.second,270,350,109,84);
  ++n;if(x!=270)++bad;std::cout<<"RETURNED entry_x "<<x<<"\n";
 }
 ++n;if(ccwObservationEntryX(-1226,-.9f,270,350,109,84)<=270)++bad;
 }
 std::cout<<"FOOTPRINT SAT equivalence "<<n<<" failures "<<bad<<"\n";return bad?1:0;
}
'''
(p/'footprint.cpp').write_text(code)
subprocess.run([shutil.which('g++'),'-std=c++17','-O2','-I',str(ROOT/'include'),str(p/'footprint.cpp'),'-o',str(p/'footprint.exe')],check=True)
r=subprocess.run([str(p/'footprint.exe')],capture_output=True,text=True);(p/'footprint_output.txt').write_text(r.stdout+r.stderr);print(r.stdout,end='');raise SystemExit(r.returncode)
