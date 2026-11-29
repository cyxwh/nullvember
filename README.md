# Nullvember 2.0 — mBot Maze Robot

Our entry for **Nullvember 2.0**, the NUS IEEE Student Branch robotics hackathon, held on 14 November 2026.

- **Platform:** Makeblock mBot with the mCore controller (Arduino Uno compatible).
- **Hardware:** base kit only. We did not win any extra components in the auction.
- **Result:** we **passed checkpoint 2** and completed Challenge 1 (1080° spin) and Challenge 2 (U-turn). We **did not pass checkpoint 3**: on Challenge 3 the robot could not stay on the black line in the middle corridor.

<p align="center"><img src="docs/poster.webp" width="360" alt="Nullvember 2.0 poster"></p>

---

## Contents
1. [Event](#event)
2. [Task requirements](#task-requirements)
3. [Maze and challenges](#maze-and-challenges)
4. [Hardware](#hardware)
5. [Code](#code)
6. [Calibration](#calibration)
7. [Post-mortem: why line following failed](#post-mortem-why-line-following-failed)
8. [Possible improvements](#possible-improvements)
9. [Files](#files)
10. [References](#references)

---

## Event

> **NULLVEMBER is back for Version 2.0!** PROTOTYPE. DESIGN. TROUBLESHOOT. BUILD.

| | |
|---|---|
| Organiser | NUS IEEE Student Branch |
| Date | Saturday 14 Nov 2026, 12:00 – 18:00 |
| Venue | LT427, SDE3 |
| Team size | 1–3 students |
| Sponsors | IEEE Control Systems Society (CSS), Centific |
| What to expect | Hands-on robotics, hardware prizes, meeting other robotics enthusiasts, free food |

## Task requirements

The full rules are in [`docs/Nullvember_2.0_Rules_and_Marking_Criteria.pdf`](docs/Nullvember_2.0_Rules_and_Marking_Criteria.pdf). The main points:

**Task:** build and program a robot from the given or auctioned components, complete the maze and its challenges, and score as high as possible.

**Hardware rules**
- During a scored run, the robot may only carry components provided by the organisers. Your own tape, screws, cardboard, batteries and so on must not be on the robot.
- Components are allocated in three stages:
  1. Every team gets an mBot base kit.
  2. A quickfire quiz earns points.
  3. Points are spent in an auction for extra components.

**Software rules**
- Open-source code, code from the internet, team members' existing code and LLM-generated code are all allowed, with no penalty.
- Any use of LLM-generated code must be declared briefly before scoring.

**Scoring rules**
- **Time-out:** a team that does not finish one complete run within 5 minutes of starting its first run scores zero.
- **Resets:**
  - Each team has 3 resets. A reset moves the robot back to a checkpoint already reached in the current run.
  - A reset before the first checkpoint starts a new run, and the interrupted run scores zero.
  - Leaving the designated area, touching the robot, or sending it commands over Bluetooth or Wi-Fi all count as a reset.
  - Only one designated team member may reset the robot during a run.
- **Score:** the best score across all completed runs counts.
  - **Time:** the 3 fastest teams receive the same bonus, the 3 slowest receive the same penalty, and everyone else receives the same middle score.
  - **Challenges:** each of the three mid-course challenges scores by difficulty. Teams declare which challenges they will attempt before each run.
  - **Reset penalty:** resetting to a checkpoint mid-run applies a progressive penalty. Resets won in the auction carry no penalty, and neither does a reset used to start a new run.

## Maze and challenges

We ran **Maze C**. The start is at the bottom of the right-hand lane (the arrow). The robot drives up the right lane, U-turns around the end of the centre wall, then drives down the middle corridor to the finish.

| Maze C from the start | Challenge locations |
|---|---|
| <img src="images/maze_c_from_start.jpg" width="360"> | <img src="images/maze_challenges_IMG_5229.jpg" width="360"> |

| Challenge | Task | Our approach | Result |
|---|---|---|---|
| 1 | **Spin 1080° in place** at the first black line after the start | Stop on the line and spin left in place, counting how many times the probes sweep across the line (once per 180°). After the last count, keep turning for a fixed time to face forward again. | ✅ |
| 2 | **U-turn** after the right-lane straight | Three steps: follow the wall to the turning point → turn left 90° in place → drive straight across the 24 cm gap → turn left 110° in place | ✅ |
| 3 | After the U-turn, **follow the black line** in the middle corridor instead of the wall | Two-probe line following, stopping at the T-bar at the end | ❌ lost the line |

The middle-corridor line is irregular. At the top is a horizontal bar, and the stem leaves it close to the centre wall (the "T-shaped start"). The line then slants away from the wall, makes a sharp turn halfway down, comes back towards the wall, and ends in a T-bar.

The table below gives positions **estimated from a photo by perspective correction, not measured**. "Down" is the distance below the top bar; "from wall" is the distance from the centre wall.

| Down (cm) | 0 | 16 | 44 | 78 | 101 (sharp turn) | 130 | 155 | 185 | 207 | 232 | 253 (T) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| From wall (cm) | 9 | 9 | 27 | 36 | 49 | 38 | 28 | 21 | 17 | 16 | bar 4–32 |

Maze dimensions measured with the iPhone Measure app:
- Right lane width: 41 cm (35 cm at the top).
- End of the centre wall to the top wall: 24 cm.
- Top line of the right lane to the end of the wall: 17–18 cm.

| | | |
|---|---|---|
| <img src="images/ar_measure_1.webp" width="220"> | <img src="images/ar_measure_2.webp" width="220"> | <img src="images/ar_measure_3.webp" width="220"> |

## Hardware

| Part | Port | Use |
|---|---|---|
| mCore controller | — | ATmega328P, CH340 USB serial |
| Left / right DC motors | M1, M2 | The left motor is mounted reversed; the code inverts it |
| Me Ultrasonic sensor | Port 3 | Mounted **facing left**; measures the distance to the centre wall for wall following |
| Me Line Follower ×1 (one module with two IR probes, left S1 and right S2, each reporting black or white) | Port 2 | Detecting cross lines, counting spins, line following |
| On-board button | A7 | Start, checkpoint selection, emergency stop |
| On-board RGB LEDs / buzzer | D13 / D8 | Show the current state |

The robot has no side-facing sensor, so we turned the ultrasonic sensor to face left and used it to steer along the centre wall. It is set back slightly into the robot so it never reads inside its ~3 cm blind zone.

Measured dimensions:
- Line probes to wheel axle: 9.5 cm.
- Robot width: 13 cm, widest across the wheels.
- Ultrasonic sensor to the robot's centreline: 2–3 cm.

| | |
|---|---|
| <img src="images/robot_IMG_5233.jpg" width="360"> | <img src="images/robot_side_IMG_5234.jpg" width="360"> |

## Code

Build [`nullvember.ino`](nullvember.ino) with the Arduino IDE or arduino-cli (FQBN `arduino:avr:uno`). It needs the Makeblock library (`MeMCore.h`).

> This is the **last version used at the competition that genuinely follows the line**. Late in the event, under time pressure, Challenge 3 was replaced by a dead-reckoning route: turns at fixed times, estimated from a photo. That version did not actually follow the line, so it is not included here.

### Structure

- **Test switch `MODE`:**

  | Value | Mode | Purpose |
  |---|---|---|
  | 0 | `MODE_RUN` | Competition run |
  | 1 | `MODE_SENSORS` | Print sensor readings over serial |
  | 2 | `MODE_STRAIGHT` | Drive straight to calibrate drift and speed |
  | 3 | `MODE_TURN` | Calibrate the 90° turn time |
  | 4 | `MODE_WALL` | Wall following |
  | 5 | `MODE_LINE` | Line following |
  | 6 | `MODE_STEPS` | Run only part of the route |
  | 7 | `MODE_SPIN` | Challenge 1 |
  | 8 | `MODE_ARC` | Arc turn |
  | 9 | `MODE_UTURN` | Challenge 2 |

- **Challenge switches:** `bool CH[4]`. If a challenge is not declared for a run, set its entry to `false` and the route takes the bypass branch.
- **Route:** `ROUTE[]` is a list of steps `{type, arg, cond}`. `cond` is `ALWAYS`, `IF_Cn` or `NO_Cn` and decides which challenge combinations run the step.
- **Start point:** press the button N times to start from checkpoint N−1, so after a reset the robot can continue from that checkpoint.
- **Wall following:** PD control with a slew-rate filter (each reading may change by at most 0.6 cm), which ignores jumps caused by the cardboard wall feet and joints.
- **Challenge 1 spin counting:** a 1080° spin sweeps the cross line 6 times. The robot stops at the 6th crossing, then turns for `SPIN_FINAL_MS` more to face forward.
- **Line following:** `actLine()` in thick-line mode, because the tape is wider than the gap between the two probes.

### Route

```
CP0 → follow wall to the first cross line (target 17) → [C1] spin 1080° → follow wall to the top line
    → follow wall 35 cm more → turn left 90° → straight 32 cm → turn left 110°      (Challenge 2)
CP1 → [C3] follow line to the T / [not C3] follow wall 6 s → forward 30 cm → END
```

## Calibration

| Parameter | Value | How we got it |
|---|---|---|
| `RIGHT_TRIM` | 0.82 | Drifted clearly left; 0.85 → 0.82 |
| `CM_PER_SEC` | 29 | 87 cm in 3 s at speed 200 |
| `TURN_90_MS` | 550 | Measured with `MODE_TURN` |
| `SPIN_FINAL_MS` | 580 | Extra turn after the 1080° count; 550 + 30 |
| `WALL_DIST_CM` | 13 | 10 was too close to the wall |
| Second left turn | 110° | In the video, a 90° command under-turned by about 20° |
| `LINE_IS_THIN` | false | The tape is wider than the probe gap; thin-line mode mistook the whole line for the T and stopped early |

[`media/uturn_test_IMG_5236.mov`](media/uturn_test_IMG_5236.mov) is the Challenge 2 test video.

**Problems we hit while debugging:**
- Uploads hung with `not in sync resp=0x00`. The cause was a Bluetooth module plugged into the mCore and holding the serial line; unplugging it fixed the upload ([photo](images/bluetooth_module_IMG_5235.jpg)).
- After re-plugging the USB cable the serial port name changed (`/dev/cu.usbserial-1120` → `-1140`), so the port had to be selected again in the IDE.

---

## Post-mortem: why line following failed

In the middle corridor the robot did not stay on the line, in two ways: it overshot the line at the turn, or it lost the line for a moment, treated that as "reached the end", and stopped halfway. We had no serial logging on the track, so the causes below are **inferred from the code and the observed behaviour**, not confirmed by logs.

### 1. T-shaped start: the robot was never on the line to begin with

- After the U-turn, the robot's centreline was about 16 cm from the centre wall (`WALL_DIST_CM` 13 plus the 3 cm ultrasonic offset). Its heading was also off by roughly ±10°: the second turn was bumped from 90° to 110° based on the video, with no feedback.
- The stem leaves the top bar only about 9 cm from the wall, so **the probes were not above the stem at all**; they were about 7 cm to the right of it.
- `actLine()` has no special handling for this:
  - For the first 1.5 s it does not check for the T, so on the top bar (both probes black) it just drives straight across.
  - Then both probes read white and it has not started tracking, so it keeps driving straight and hopes to hit the line, giving up only after 3 s.
- The stem soon slants to the right, so the robot drives **diagonally across** it. The probe gap is narrower than the tape, the line passes under the probes only briefly at that angle, the correction is too small, and the robot slides right over the line.

### 2. Thick tape plus two on/off probes gives too little information

- The two probes give only 4 states (each black or white), and the tape is wider than the gap between them. Centred on the line, both read black. A small offset gives one black and one white. A larger offset gives both white.
- **"Both white" cannot tell whether the robot is left or right of the line.** The code relies on `last`, the side where one probe most recently left the line. But `last` only updates in the one-black-one-white state, which may last only a loop or two (or be skipped entirely) on a sharp turn or a diagonal crossing, so the memory is stale or wrong.
- The control is bang-bang: inner wheel −40, outer wheel 140, no proportional term. It wobbles on straights and still does not turn hard enough on sharp turns.

### 3. "Reached the T" looks exactly like "lost the line at a turn"

- The code treats "both probes going from black to white **at the same time**" as the T-bar, drives straight 0.4 s more, and ends line following. Then it runs the last step (forward 30 cm) and stops at `END`.
- But when the line is wider than the probe gap, **a sharp turn or a diagonal crossing also makes both probes go white almost together**. That is misread as the T, so the robot drives 30 cm and stops mid-course, which matches what we saw: "it lost the line for a while and then just stopped".
- An earlier version was simpler but had the same flaw: once tracking, losing the line for 0.5 s counted as the end, so it stopped at the first sharp turn.

### 4. Testing process

- `MODE_LINE` was never tested on its own on the real curves. Three rounds of changes (thin line → thick line → line search plus wall-following fallback) were **guesses based on what we saw**, and each one went straight into a full run.
- There was no way to record anything on the track: with USB unplugged there is no serial output, and nothing was logged to memory for later. We had only the LED colours and our eyes.
- Time allocation: most of the time went into the upload problem (the Bluetooth module), straight and turn calibration, and Challenges 1 and 2. Too little was left for Challenge 3, the hardest one.

---

## Possible improvements

### A. Switch to edge following to fix the missing information

The tape is wider than the probe gap, so instead of keeping both probes over the **middle** of the line, keep them **straddling one edge**. For the left edge: left probe on white, right probe on black.

| Left | Right | Meaning | Action |
|---|---|---|---|
| White | Black | Exactly on the left edge | Go straight |
| Black | Black | Drifted into the tape (too far right) | Steer left |
| White | White | Drifted off the tape (too far left) | Steer right |
| Black | White | Crossed the whole line, or hit a bar or junction | Stop and decide |

Now "both white" has a definite direction, with no need for the `last` memory. On a sharp turn, follow the edge on the **inside** of the turn. This is standard edge following: as long as the robot knows which edge it is on, it always knows which way to correct (see [references](#references) 1 and 2).

### B. Handle the T-shaped start: stop on the bar, then spin in place to find the stem (recommended)

This is the same idea as the Challenge 1 spin count: **put the axle at a known position and spin in place, so the probes sweep a circle**. The stem must cross that circle, so there is no guesswork.

**Geometry** (robot facing down the corridor, centre wall on its left):

```
  centre wall   stem (≈9 from wall)   robot centreline (≈16 from wall)
       |              |                     |
  =====|==============+=====================O=====  top bar: axle O sits on it
       |              |                     |
       |              ✕ ← ← ← ← ← ←         |       probes reach the stem after ≈47° left (6.4 cm below the bar)
       |              |               ↖     |
       |              |                  ↖  ●       probe start: 9.5 cm ahead of O, on white floor
       |              |                     |
       |              ↓ stem goes down      ↓ robot faces down
```

- The probes are `SENSOR_TO_AXLE_CM` = 9.5 cm ahead of the axle, so spinning in place moves them along a circle of radius 9.5 cm.
- The stem is about 7 cm left of the robot's centreline (16 − 9). The circle meets the stem after turning left **θ = asin(7 / 9.5) ≈ 47°**, about 6.4 cm below the bar. The stem runs straight for its first 16 cm below the bar, so the intersection lands on that straight part.
- The bar lies at ±90° on either side of the axle. As long as the spin stays under 90°, **the first black the probes see is the stem**, never the bar.

**Steps:**

1. After the U-turn, follow the wall and **stop as soon as both probes are on the top bar** (the existing `WALL_CROSS` step). The robot's position along the corridor is now known.
2. Drive straight 9.5 cm so **the axle sits on the bar**. Both probes are now on the white floor just below the bar.
3. **Spin left slowly in place** (slower than `SPEED_TURN`, e.g. 100) until either probe reads black. Record the turn time and convert it to the angle θ.
   - θ between 25° and 75°: the stem has been found.
   - Still all white at about 80°: the robot's lateral position or heading is too far off. **Turn back to the start and sweep right**, up to 80°.
   - Black only after 85°: that is almost certainly the bar. Treat it as not found.
4. Once found, switch to **edge following** (see A) at low speed for the first 20 cm. The robot is still angled about θ off the line; at low speed the edge follower straightens it out while moving. The stem soon slants right, so its **right edge** is the easier one to follow.

**Parameters worth adjusting:**
- Lower the wall-following target after the U-turn (e.g. centreline 13 cm from the wall). The lateral gap to the stem drops from 7 cm to about 4 cm and θ from 47° to about 25°, so there is less to straighten out after finding the line.
- Challenge 1 already showed that "axle on the line, spin in place, count lines with the probes" is reliable on this robot, so this step can reuse the same turn speed and calibration.

An alternative is a deliberate diagonal crossing. Since the stem slants right, angle the robot slightly left so it is guaranteed to cross the stem from left to right. But the probes spend very little time on the line in a diagonal crossing, which is exactly where the robot slid off during the competition, so it is less reliable than spinning in place.

### C. Separate "reached the T" from "lost the line"

- Only allow the T to be detected once the **distance travelled** is close to the expected value (80% of about 250 cm).
- The T looks like "both black" for a distance matching the bar width, followed by both white. In edge following it also shows up as black/white (the whole line crossed).
- Treat every other "both white" as a **lost line**: search for it, and do not end line following.

### D. Turn handling

- **Adaptive speed:** slow down when the robot has been correcting for several loops in a row; a slower robot has more time to correct on a sharp turn (reference 3).
- For the known sharp turn (about 100 cm down), treat it like a right-angle turn: when the line is lost, **spin in place towards the last edge seen** until the line is found again (reference 4).
- Mounting the line sensor **further forward** gives more look-ahead, so turns are seen earlier. This only repositions an organiser-provided part, so it is within the hardware rules.

### E. Correct the heading after the U-turn

Use the left-facing ultrasonic sensor to align by "minimum reading": rock the robot slightly left and right in place; at the minimum reading the body is parallel to the wall. A smaller heading error makes the T-start search more reliable.

### F. Testing method

- Test `MODE_LINE` on its own on **the real line** first: the top T, the diagonal, the sharp turn and the end T, one section at a time.
- Add an **in-memory ring-buffer log**: record `{time, L, R, state}` every 20 ms and dump it over serial after a button press, so a run on the track can be reviewed afterwards, including the exact moment the line was lost.
- Give each state its own LED colour and film runs in slow motion on a phone to match against.
- Start iterating on the hardest challenge first.

---

## Files

```
nullvember.ino                                      Arduino code (last genuine line-following version)
docs/Nullvember_2.0_Rules_and_Marking_Criteria.pdf  Competition rules and marking criteria
docs/poster.webp                                    Event poster
images/maze_c_from_start.jpg                        Maze C from the start
images/maze_overview_IMG_5228.jpg                   Maze overview
images/maze_challenges_IMG_5229.jpg                 Challenge locations
images/ar_measure_{1,2,3}.webp                      Maze measurements with the iPhone Measure app
images/robot_IMG_5233.jpg, robot_side_IMG_5234.jpg  The robot
images/bluetooth_module_IMG_5235.jpg                Bluetooth module that blocked uploads
media/uturn_test_IMG_5236.mov                       Challenge 2 (U-turn) test video
```

The photos were taken on the day. The originals were deleted, so these are downscaled copies.

## References

1. Intro to Robotics PBL — [Proportional Control with Two Sensors](https://introtoroboticspbl.readthedocs.io/en/latest/course/line_following/proportional_control_with_two_sensors.html): proportional control with two probes, and why a robot following one edge cannot tell which side of the line it is on.
2. EDIC NUS Arduino Workshop — [Line Follow Design](https://edic-nus.github.io/arduino-ws-docs/line_follow_design.html): edge following with a "last edge seen" memory; treats all-black as a checkpoint bar and drives through it.
3. Science Buddies Ask an Expert — [line follower discussion](https://www.sciencebuddies.org/science-fair-projects/ask-an-expert/viewtopic.php?p=75579): wider lines and gentler curves are easier to follow; slow down if the robot cannot keep up.
4. Pololu Forum — [How to take acute angles](https://forum.pololu.com/t/how-to-take-acute-angles-using-qtr-8a-rc-for-a-line-follower/17271): handle sharp and right-angle turns with a pre-programmed in-place turn, then return to normal line following.
5. Cornell ECE 3400 — [Milestone 1](https://pages.github.coecis.cornell.edu/sh974/ECE_3400/Milestone1.html): both probes seeing the line marks a junction; turn towards the target direction until the probes leave the line.
