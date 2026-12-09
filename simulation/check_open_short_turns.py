"""Source-backed Open 1.5 m policy, learned lengths and motor-profile checks.

Hardware observations are synthetic. No upload or robot movement. Boundary
speed is deliberately not guaranteed where braking is forbidden until 1.5 m.
"""
from pathlib import Path
import shutil
import subprocess

import review_open_challenge_20261027 as audit
from check_connector_servo_resume import block

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'local_workspace/open_speed_guard/short_turns'


def check(prefix, nav, historical, helpers):
    OUT.mkdir(parents=True, exist_ok=True)
    motor = (ROOT / 'src/motor_control.cpp').read_text()
    prefix += r'''
enum{MODE_NONE,MODE_OPEN_CHALLENGE};int current_mode=MODE_OPEN_CHALLENGE;
float active_acceleration_limit=DEFAULT_ACCELERATION;
bool speed_measurement_ready=false;
void service_motor_output(){} void pid_speed(){}
''' + block(motor, motor.index('void drive_loop()'))
    driver = r'''
void begin(int sign,int turn=2,float learned=0){
 navigation_disable();acc=500;reset();navigation_set_speed(OPEN_STRAIGHT_SPEED_MM_S);
 selectSide(sign);nav_turn_count=turn;nav_completed_rounds=turn/4;
 nav_start_distance=current_distance=target_distance=0;
 current_speed=measured_speed=800;current_acceleration=0;
 nav_open_straight_lengths[turn%4]=learned;drive_profile_restart_pending=false;
}
int main(){
 int corners=0;
 for(int sign:{-1,1})for(int turn:{0,2,6,10,11})
 for(float approach:{400.f,1499.f,1499.99f,1500.f,1500.01f,2000.f}){
  begin(sign,turn);current_distance=approach;
  const int expected=approach<1500?800:300;
  for(int n=0;n<3;++n){knownFrames(sign,9999);tick(30);}
  assert(nav_state==NAV_TURNING&&target_speed==expected);
  assert(nav_turn_angle==90*sign&&nav_turn_count==turn+1);
  // Full arc travel crosses the cutoff even for a short approach. The speed
  // decision must remain fixed until the gyro confirms completion.
  current_distance+=1200;angle=nav_gyro_target+45*sign;tick();
  assert(nav_state==NAV_TURNING&&target_speed==expected&&set_degree==-25*sign);
  angle=nav_gyro_target+90.1f*sign;tick();
  assert(nav_state==NAV_FOLLOWING&&!nav_open_caution);
  assert(fabsf(nav_start_distance-current_distance)<.001f);
  angle=nav_gyro_target;knownFrames(sign,300);tick();
  assert(target_speed==(turn==11?300:800));
  ++corners;
 }
 std::cout<<"PASS "<<corners<<" mirrored corner cases: below 1500 mm=800, at/above=300; arc travel cannot flip the decision\n";
 for(int sign:{-1,1})for(int turn:{2,6,10})for(float learned:{0.f,960.f,2060.f,2660.f})
 for(float distance:{400.f,900.f,1200.f,1499.99f}){
  begin(sign,turn,learned);current_distance=distance;
  knownFrames(sign,300);tick();assert(target_speed==800&&!nav_open_caution);
 }
 for(int sign:{-1,1}){
  begin(sign);current_distance=1500;knownFrames(sign,300);tick();
  assert(target_speed==360&&nav_open_caution);
  current_distance=1499;knownFrames(sign,300);tick();assert(target_speed==360); // Existing latch.
  begin(sign,6,2660);current_distance=1500;knownFrames(sign,300);tick();
  assert(target_speed==800&&!nav_open_caution); // Known long section retains sprint.
  current_distance=2600;knownFrames(sign,300);tick();assert(target_speed==360);
 }
 std::cout<<"PASS no predictive speed reduction below 1500 mm, learned-long continuation and guard latch\n";
 int profiles=0;float unknownBoundary=0;
 for(int sign:{-1,1})for(float dt:{.001f,.010f,.020f,.050f})
 for(float initial:{0.f,360.f,800.f})for(int scenario:{0,1,2}){
  begin(sign,scenario==0?2:6,scenario==0?0:(scenario==1?2060:2660));
  current_speed=measured_speed=initial;last_loop_time=dt;
  bool braked=false,crossed=false;float boundary=scenario==0?1500:(scenario==1?2000:2600);
  for(int step=0;step<20000;++step){
   knownFrames(sign,300);tick(uint32_t(dt*1000));
   if(!braked&&target_speed==360){assert(current_distance>=1500);braked=true;}
   if(current_distance<1500)assert(target_speed==800);
   drive_loop();current_distance=target_distance;measured_speed=current_speed;
   if(!crossed&&current_distance>=boundary){
    if(scenario==0)unknownBoundary=fmaxf(unknownBoundary,current_speed);
    if(scenario==2)assert(current_speed<=360.5f);
    crossed=true;
   }
   if(crossed&&braked&&current_speed<=360.5f)break;
   assert(step<19999);
  }
  assert(crossed&&braked&&current_speed<=360.5f);++profiles;
 }
 std::cout<<"PASS "<<profiles<<" production motor profiles; unknown-section speed at 1500 mm can remain "
  <<unknownBoundary<<" mm/s because braking starts there\n";
 for(int sign:{-1,1}){
  begin(sign,0);const float lengths[]={2060,1660,2260,1860};
  for(int corner=1;corner<=12;++corner){
   int section=nav_turn_count%4;float length=corner==1?401:lengths[section];
   current_distance=nav_start_distance+length;
   knownFrames(sign,9999);tick(30);tick();assert(nav_state==NAV_FOLLOWING);
   if(corner==1)for(float stored:nav_open_straight_lengths)assert(stored==0);
   for(int n=0;n<2;++n){knownFrames(sign,9999);tick(30);}
   assert(nav_state==NAV_TURNING&&nav_turn_count==corner);
   if(corner>1)assert(fabsf(nav_open_straight_lengths[section]-lengths[section])<.1f);
   if(corner<=4)assert(nav_open_straight_lengths[0]==0);
   current_distance+=250;angle=nav_gyro_target+90.1f*sign;tick();angle=nav_gyro_target;
   if(corner==4)assert(open_straight_limit()==1500);
   if(corner>=5&&corner<12)assert(fabsf(open_straight_limit()-(lengths[corner%4]-60))<.1f);
  }
  knownFrames(sign,300);tick();assert(target_speed==300);
  current_distance=nav_start_distance+501;tick();assert(nav_state==NAV_STOPPED&&target_speed==0);
  current_speed=measured_speed=0;tick();assert(navigation_is_complete());
  navigation_disable();navigation_enable();for(float stored:nav_open_straight_lengths)assert(stored==0);
 }
 begin(1,6,2060);current_distance=2300;open_record_straight();assert(nav_open_straight_lengths[2]==2060);
 current_distance=1960;open_record_straight();assert(nav_open_straight_lengths[2]==1960);
 current_distance=3500;open_record_straight();assert(nav_open_straight_lengths[2]==1960);
 navigation_disable();assert(acc==500);
 navigation_set_obstacle_mode(true);navigation_set_speed(220);acc=425;navigation_enable();
 current_distance=nav_start_distance+400;knownFrames(1,300);tick();assert(target_speed==220&&acc==425);
 nav_state=NAV_TURNING;nav_turn_angle=90;nav_turn_count=2;angle=nav_turn_start_angle=0;tick();
 assert(target_speed==OBSTACLE_FIRST_LAP_CORNER_SPEED);
 navigation_disable();assert(acc==425);navigation_set_obstacle_mode(false);navigation_enable();assert(acc==1200);
 navigation_set_speed(800);frames(300,300);tick();assert(target_speed==360);
 std::cout<<"PASS twelve-corner learning, partial start, fresh frames, reset, finish, discovery and Obstacle isolation\n";
}
'''
    compiler = shutil.which('g++') or shutil.which('clang++')

    def run(name, navigation, success):
        source, binary = OUT / f'{name}.cpp', OUT / f'{name}.exe'
        source.write_text(prefix + audit.without_includes(navigation) + helpers + driver)
        built = subprocess.run([compiler, '-std=c++17', '-O2', '-I', str(ROOT/'include'),
                                str(source), '-o', str(binary)], capture_output=True, text=True)
        (OUT/f'{name}_build.txt').write_text(built.stdout+built.stderr)
        if built.returncode:
            raise RuntimeError(built.stderr)
        result = subprocess.run([str(binary)], capture_output=True, text=True)
        (OUT/f'{name}_output.txt').write_text(result.stdout+result.stderr)
        if success and result.returncode:
            raise RuntimeError(result.stdout+result.stderr)
        if not success and result.returncode == 0:
            raise AssertionError(f'Negative control unexpectedly passed: {name}')
        if success:
            print(result.stdout, end='')

    run('current', nav, True)
    early = nav.replace('traveled >= OPEN_MIN_BRAKE_APPROACH_MM &&', '')
    assert early != nav
    run('early_brake_negative_control', early, False)
    slow = nav.replace('? OPEN_STRAIGHT_SPEED_MM_S : OPEN_CAUTION_SPEED_MM_S;',
                       '? OPEN_CAUTION_SPEED_MM_S : OPEN_CAUTION_SPEED_MM_S;')
    assert slow != nav
    run('all_slow_turns_negative_control', slow, False)
    fast = nav.replace('? OPEN_STRAIGHT_SPEED_MM_S : OPEN_CAUTION_SPEED_MM_S;',
                       '? OPEN_STRAIGHT_SPEED_MM_S : OPEN_STRAIGHT_SPEED_MM_S;')
    assert fast != nav
    run('all_fast_turns_negative_control', fast, False)
    print('PASS negative controls: early braking, all-slow turns and all-fast turns are rejected')


if __name__ == '__main__':
    audit.main(check, run_legacy=False)
