# Open sprint, learned straight lengths and braking, 2026-12-09

## Current follow-up: 800 mm/s and 1.5 m short-turn rule

The user clarified that an Open turn should reduce speed only after at least
1,500 mm of approach travel. Below that threshold, the full Open target applies
through the entire turn. They also recalled the older 800 mm/s version:
`9e3a534` indeed configures `OPEN_CHALLENGE_STRAIGHT_SPEED_MMS = 800`, discovery
400 and corners 500 for the 30:1 motor. That source setting does not establish
physical acceptance of 800 mm/s. The current change restores the 800 straight
ceiling while retaining the requested 360 mm/s scan/discovery setting.

At confirmed corner detection, approach distance is measured from enable or
the preceding completed turn. Below 1,500 mm the selected turn target is
800 mm/s; at exactly 1,500 mm or above it is 300 mm/s. This selection is held
throughout the arc: encoder travel during the arc cannot change a short turn
to a slow turn. The usual gyro completion resets the straight-distance origin.
The same rule applies in both directions and all three laps. Operator speed
settings below these ceilings continue to cap the targets.

Predictive straight braking is also forbidden before 1,500 mm, including on
learned short sections. The unknown-section fallback is now 1,500 mm. Learned
lengths still place later braking points on long sections in laps two/three,
subject to this new minimum brake-start distance. A previously latched brake
does not clear on encoder jitter; only completion/new enable clears it.
Finish/runout, emergency stops, gyro handling, ToF confirmation, steering and
Obstacle behavior retain their preceding logic. The Open acceleration ceiling
remains 1,200 mm/s² (1,040 at an 800 target) and release 2,400 mm/s³.

This supersedes the earlier promise of reaching scan speed by a fixed boundary:
at 1,500 mm the robot can still have the 800 mm/s profile, since braking is only
allowed to start there. A learned 2 m section can consequently pass its prior
scan-speed deadline before the ramp reaches 360. The tests establish the
requested speed-command policy, not physical corner clearance or safe traction.

`simulation/check_open_short_turns.py` (also invoked by the existing
`check_open_speed_guard.py` entry point) passed 60 mirrored corner cases,
including 1,499.99 / 1,500 / 1,500.01 mm and arcs crossing the threshold.
It also passed 72 production drive-loop profiles, no-early-brake cases for
unknown/short/long learned sections, twelve-corner learning and reset,
finish/discovery, acceleration restoration and Obstacle isolation. Three
negative controls reject early predictive braking, universally slow turns and
universally fast turns. All 560 historical wall-control scenarios / 11,200
commands and 40,000 default motor-ramp comparisons still match.

Generated checks are under `local_workspace/open_speed_guard/short_turns/`.
IDE-managed M7 build `SUCCESS`: RAM 434,968/523,624 B,
Flash 646,280/786,432 B, binary 650,008 B, SHA-256
`19be956a5d29ac035ad236f0b6c1594a60799310826e5945fe044a2d0b12e944`.
Build log: `local_workspace/open_speed_guard/m7_short_turns_build.txt`.
M4 is unaffected and was not built.
No upload or robot movement. Next verify normal Open CW/CCW runs, especially
short approaches followed by the full-speed arc and actual braking after
1,500 mm. The portable [USB intake](../evidence/log_intake/20261209_open_threshold/README.md)
preserves 26 originals encountered during this work, including seven new
parking logs awaiting separate review; no parking behavior was changed.

## Earlier follow-up: 720 mm/s and learned lengths

The user requested another pace increase, 20% faster scanning and later
braking on known long sections in laps two and three. They explicitly chose
braking from learned length rather than a fixed 2 m brake trigger.

Open now requests 720 mm/s on sprint sections and 360 mm/s during initial
direction discovery and after the straight guard. Turns and final runout
retain 300 mm/s. Its temporary acceleration ceiling is 1,200 mm/s²;
the existing target-dependent ramp permits 936 mm/s² at the 720 target.
Open-only acceleration release is 2,400 mm/s³. These are configured targets,
not measurements of the motor's physical maximum. PID gains, PWM ceiling,
ToF timing/filtering/fresh-frame confirmation, steering, turn geometry and
Obstacle behavior are unchanged by this follow-up.

Four encoder lengths are indexed by completed-turn count modulo four, in
travel order for either direction. A length runs from completed turn to
confirmed next corner; it is not an independent physical wall measurement.
Only the existing confirmed-corner transition records it. The initial
partial start section is excluded. Sections 1–3 become known on lap one;
section 0 first becomes measurable on its complete passage early in lap two.
The current run keeps the shortest accepted observation per section, between
650 and 3,000 mm, and clears all lengths on a new enable.

On laps two and three, the speed guard uses the matching learned length
minus 60 mm. The production motor-profile prediction determines when to
brake to 360 mm/s by that limit. For example, a 2,060 mm observation yields
a 2,000 mm limit; the command remains 720 past 1,200 mm and drops before
2,000 as required by the braking profile. Unlearned sections and lap one
keep the 1,200 mm limit. Existing turn detection always takes priority and
requests 300 mm/s immediately. No learned distance triggers a turn.

The updated `simulation/check_open_speed_guard.py` passed 288 production
navigation/drive-loop scenarios across CW/CCW, 1/10/20/50 ms ticks, three
initial speeds, three initial accelerations and unknown/learned short/long
lengths. In all 280 scenarios with sufficient initial braking distance the
profile was at most 360 mm/s at its limit. Eight artificial entries with
720 mm/s and +936 mm/s² into a 900 mm straight cannot physically reach the
limit speed in that distance; they correctly command braking immediately.
Normal turns enter at 300 mm/s. All learned-long scenarios reached 720 mm/s
and retained that command past the old 1,200 mm guard. Full twelve-corner
tests verify indexing, cached-frame rejection, partial-start and turn-travel
exclusion, reset, shorter-observation retention and Obstacle isolation.
Negative controls for braking only at the boundary and ignoring learned
lengths both fail as expected.

The 1,200 mm rest-to-limit motor-profile example is now 2.61 s, versus 4.51 s
at the original 300 mm/s ramp; these terminal speeds differ (360 vs 300).
This is not a measured lap time. All 560 historical wall-control scenarios
(11,200 commands) and 40,000 default motor-ramp comparisons still match.

Final IDE-managed incremental M7 build succeeded: RAM 434,968/523,624 B,
Flash 646,216/786,432 B, binary 649,944 B, SHA-256
`d9e87fb3051d0c194312e7ef04949a5442ec60a76400f7ae6ca6c1d411203d16`.
Build log: `local_workspace/open_speed_guard/m7_learned_build.txt`.
M4 is unaffected and was not built. No upload or robot movement in this task.
Startup remains Obstacle; lowercase `l` selects Open until reset.

Next use normal Open CW/CCW runs to verify actual scanning, corner clearance,
measured braking and `[OPEN] Learned section` / `Straight guard` events.
Sensor delay, encoder slip and real actuator tracking remain unmeasured at
these speeds. Existing parking work and evidence were preserved.

## Preceding implementation: 600 mm/s and fixed 1.2 m guard

The requested change raises the Open straight target to 600 mm/s and brakes
back to the preceding cold-start pace of 300 mm/s before 1,200 mm without a
completed turn. Distance starts at enable and resets only after a completed
90-degree turn. The caution latch persists until that completion. Turns,
initial direction discovery and the final runout retain 300 mm/s. Open entry
explicitly selects its own target instead of inheriting Obstacle's 220 mm/s.

Git history contains 400 mm/s in `4d8e475`'s `src/wall_follower.cpp`, reduced
to 300 mm/s in `d17d0d5` for the older 50:1 motor. The present configuration
has a 30:1 motor and already uses a 600 mm/s later-lap straight ceiling.
This is a configured ceiling, not a measurement of the drivetrain's physical
maximum or proof of safe field performance.

Open temporarily sets the acceleration ceiling to 1,000 mm/s²; the existing
target-dependent ramp limits a 600 mm/s request to 780 mm/s². Acceleration
release uses 2,000 rather than 500 mm/s³ only while the active mode is Open.
This removes the long positive-acceleration tail when braking. The preceding
acceleration setting is restored on disable and completed stop. Other modes
retain the default ramp and its existing optional-argument behavior.

Before each sprint command, navigation predicts the production jerk-limited
brake profile from the greater of profile and measured speed, allowing for
positive acceleration, 80 ms reaction and 25 mm reserve. It latches the lower
target when the remaining distance reaches that prediction. A detected
corner requests 300 mm/s in the detection tick. A turn detected before the
guard still needs physical braking while entering its arc.

The twelve-turn finish now takes priority over gap/wall processing and starts
the existing controlled stop independently of wall availability. Discovery's
ToF budget is restored when navigation is disabled.

## Validation

- `simulation/check_open_speed_guard.py` executes full navigation, actual
  motor commands and `drive_loop()` with simulated encoder, heading and ToF.
  All 72 combinations passed: both directions, 1/10/20/50 ms ticks,
  initial speeds 0/300/600 mm/s and accelerations 0/390/780 mm/s².
  Every sprint reached 600 mm/s; maximum profile speed at the 1,200 mm
  boundary was 300 mm/s. Latching, early corner commands, next-turn restart,
  acceleration restoration and Obstacle isolation passed. Replacing the
  predicted brake trigger with a trigger at 1,200 mm fails the negative control.
- At 10 ms ticks, the modeled 1,200 mm from rest takes 2.92 s versus 4.51 s
  for the previous 300 mm/s/default ramp. This excludes turns and discovery;
  it is not a measured lap-time prediction.
- `simulation/check_drive_profile_timing.py`: 40,000 comparisons against
  `861ed8e`, zero speed difference outside Open.
- `simulation/check_open_wall_following_20261028.py`: all 560 scenarios and
  11,200 steering commands match the historical baseline at its 300 mm/s
  setting. The full Open mission, fresh-frame, finish and mode-switch checks
  also pass.
- `simulation/check_runtime_safety.py`: all host regressions pass.
- `simulation/review_runtime_edges_20261027.py`: production drive-loop timing,
  restart and repeated slow-tick checks pass. The later, unrelated archived
  corner-view extraction cannot find its removed source pattern; the entire
  historical script is not claimed as passing.

Generated fixtures, outputs and the build log are under
`local_workspace/open_speed_guard/` and the existing audit output directories.
IDE-managed incremental M7 build succeeded: RAM 434,936/523,624 B,
Flash 644,472/786,432 B, binary 648,200 B, SHA-256
`59f173ce395bcbf114a94d3186dd6ec85138f273a564b417e9464ffe6e5b4838`.
M4 does not consume the changed settings or drive code and was not built.
No new USB logs, upload or robot movement. Existing parking work is retained.
Startup remains Obstacle; serial lowercase `l` selects Open for the power cycle.

## Physical follow-up

Upload M7 normally, select Open and verify normal CW and CCW runs. Compare
target/measured speed and encoder distance around the guard, actual corner
clearance, straight tracking and controlled finish. Preserve original logs.
Tyre slip, tracking lag and the reserve's adequacy remain unmeasured.
The initial 300 ms discovery and long-range filtering delay, and a healthy but
unchanging heading during a turn, remain the limitations recorded in the
[earlier Open review](OPEN_CHALLENGE_REVIEW_20261027.md).
