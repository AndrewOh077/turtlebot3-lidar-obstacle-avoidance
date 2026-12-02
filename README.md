# LiDAR Obstacle Avoidance for TurtleBot3 (ROS 2 + Gazebo)

A reactive obstacle-avoidance controller for a simulated TurtleBot3, plus a small
evaluation tool that measures how well it performs. I used the measurements to find
two failure modes in my first controller and fixed them one at a time:

- **v1**: reactive controller. It got stuck oscillating at larger safe distances.
- **v2**: added a state machine with hysteresis, which removed the oscillation.
- **v3**: replaced the cone-shaped "front" check with a robot-width corridor,
  which stopped it from turning away from obstacles that weren't in its path.

![Demo: Gazebo simulation and RViz LiDAR view side by side](demo.gif)

*Left: Gazebo simulation. Right: RViz showing the robot's live 2D LiDAR scan (3x speed).*

**Stack:** ROS 2 Jazzy · Gazebo Harmonic · RViz2 · Python (rclpy) · Ubuntu 24.04 (WSL2)

---

## Results at a glance

![v1 vs v2 vs v3 comparison](comparison.png)

With a 0.7 m safe distance (2-minute runs):

| | v1 | v2 | v3 |
|---|---|---|---|
| Distance traveled | 3.06 m | 13.56 m | **16.18 m** |
| Time stuck | 95 s | 0 s | **0 s** |
| Command switches | 455 | **43** | 48 |
| Near-collisions (< 0.18 m) | 0 | 0 | 0 |
| Closest approach | 0.29 m | 0.27 m | 0.22 m |

**v3 traveled 5.3x farther than v1 and 19% farther than v2, matching the distance
of the tighter 0.5 m setting, with no near-collisions and no time stuck.** The
trade-off: v3 passes closer to obstacles beside its path (closest approach 0.22 m
vs 0.27 m for v2), though still above the 0.18 m near-collision threshold.

---

## How it works

```mermaid
flowchart LR
    subgraph Gazebo["Gazebo simulation"]
        R[TurtleBot3 Burger<br/>+ 360° LiDAR]
    end
    R -- "/scan<br/>(LaserScan)" --> A[obstacle_avoider<br/>Python node]
    A -- "/cmd_vel<br/>(TwistStamped)" --> R
    R -- "/scan, /odom" --> M[metrics<br/>evaluator node]
    A -. "/cmd_vel" .-> M
    R -- "/scan, /tf" --> V[RViz2]
    M --> C[(results.csv)]
```

1. The robot's LiDAR publishes 360 distance readings on `/scan`.
2. The controller measures the distance to the nearest obstacle **ahead**
   (a ±30° cone in v1/v2, a robot-width corridor in v3).
3. If the path is clear it drives forward; otherwise it rotates in place toward the
   side (left or right) with more free space.
4. The evaluator subscribes to `/odom`, `/scan` and `/cmd_vel` and logs the metrics
   below for a fixed duration.

### Metrics (`metrics.py`)

| Metric | Meaning |
|---|---|
| `distance_m` | Total distance traveled, integrated from `/odom` |
| `danger_events` | Times the closest LiDAR reading dropped below 0.18 m (near-collision) |
| `min_clearance_m` | Closest approach to any obstacle |
| `stuck_time_s` | Time spent moving < 5 cm per 5 s window |
| `state_switches` | How often the command changed between FORWARD / LEFT / RIGHT |

---

## The story: v1 → v2 → v3

### Step 1: Tuning the safe distance (v1)

I first measured v1 at three safe distances (2-minute runs in the
`turtlebot3_world` map).

| Safe distance | Distance (m) | Near-collisions | Min clearance (m) | Stuck (s) |
|---|---|---|---|---|
| 0.3 m (3 runs) | 16.35 – 16.47 | 11 – 14 | 0.127 – 0.130 | 0 |
| 0.5 m (2 runs) | 16.22 – 16.26 | 0 | 0.182 – 0.237 | 0 |
| 0.7 m (2 runs) | **0.56 – 3.06** | 0 | 0.293 – 0.398 | **95 – 115** |

- 0.3 m → 0.5 m: near-collisions dropped from 11–14 to 0 **with no loss in distance**.
- 0.7 m: the robot was almost completely stuck.

### Step 2: Diagnosing the stall

In 0.7 m runs the robot "danced" in place, rotating left, then right, then left
again. The logs and metrics confirmed it: **455 command switches in 2 minutes**.

v1 makes every decision from the **current scan only**, with no memory:

- **Left/right oscillation:** while turning left, the right side starts to look
  more open, so it turns right, then left again, and so on.
- **Forward/turn chattering:** when the front distance hovers around the threshold
  (e.g. 0.49 m ↔ 0.51 m), it flips between FORWARD and TURN many times per second.

### Step 3: Fix #1, state machine + hysteresis (v2)

`obstacle_avoider_v2.py` turns the controller into a small state machine:

```
FORWARD ──(front < SAFE)──────────────▶ TURNING  (direction chosen once)
TURNING ──(front > SAFE + HYSTERESIS)──▶ FORWARD
```

- **Direction commitment:** once a turn starts, it keeps the same direction until
  the path is clear.
- **Hysteresis (0.15 m):** it starts turning below `SAFE` but only drives forward
  again once the front is clear beyond `SAFE + 0.15 m`.

**Result at 0.7 m:** distance 3.06 → 13.56 m, command switches 455 → 43, stuck time
95 → 0 s. But v2 still covered less distance at 0.7 m than at 0.5 m (13.56 vs 16.35 m).

### Step 4: Diagnosing the remaining gap

Watching v2 at 0.7 m, it still turned away from pillars that were clearly **beside**
its path, not in it. The cause was the shape of the "front" check: a ±30° cone
widens with distance. At 0.7 m it spans about ±0.35 m sideways, roughly 4x the
robot's half-width (~0.09 m), so off-path pillars triggered turns.

### Step 5: Fix #2, robot-width corridor (v3)

`obstacle_avoider_v3.py` keeps v2's state machine but replaces the cone with a
rectangle the width of the robot's path. Each LiDAR point is converted to robot
coordinates (x forward, y left), and only points inside the corridor count:

```
0 < x < SAFE_DISTANCE   and   |y| < 0.20 m
```

I chose the corridor half-width (0.20 m = robot half-width + 0.11 m margin) with a
quick parameter sweep in a simplified 2D simulation before testing in Gazebo:
0.15 m passed too close to pillars (near-collisions), and 0.22 m started losing
distance again.

### Step 6: Verification

| Version | Safe distance | Distance (m) | Command switches | Stuck (s) | Near-collisions | Min clearance (m) |
|---|---|---|---|---|---|---|
| v1 | 0.5 m | 16.22 | 69 | 0 | 0 | 0.182 |
| v2 | 0.5 m | 16.35 | **28** | 0 | 0 | **0.256** |
| v3 | 0.5 m | **16.43** | 46 | 0 | 0 | 0.196 |
| v1 | 0.7 m | 3.06 | 455 | 95 | 0 | **0.293** |
| v2 | 0.7 m | 13.56 | **43** | 0 | 0 | 0.274 |
| v3 | 0.7 m | **16.18** | 48 | **0** | 0 | 0.219 |

**Takeaways**
- v2 removed the oscillation; v3 removed the off-path false alarms.
- v3 makes the safe distance a real tuning knob: 0.7 m now travels as far as 0.5 m.
- v3 switches commands more than v2 because it drives forward more often and so
  meets more obstacles, but nowhere near v1's oscillation.
- **Trade-off:** v3 passes closer to obstacles beside its path. If more side
  clearance were needed, the corridor could be widened at the cost of distance.

Raw data: [`results.csv`](results.csv)

---

## Safety issue found along the way

When the controller process was killed during testing, the robot **kept executing
its last velocity command** and drove into the walls, because the node died before
it could send a stop. All controllers now handle `SIGINT`/`SIGTERM` themselves and
always publish a zero-velocity command before shutting down. On a real robot, this
should be backed by a command timeout (watchdog) on the base controller.

---

## Limitations & next steps

- **Short runs:** each configuration was measured over 2-minute runs (1–3 runs per
  configuration, from different starting positions). More runs would give tighter
  confidence intervals.
- **Simulation only:** not yet tested on a physical robot or with sensor noise.
- **Corridor ignores obstacles beside the robot.** This is fine for an in-place
  turning robot, but a wider robot or one that turns while moving would need a
  swept-path check.
- **Purely reactive:** no map or goal. A natural extension is SLAM + Nav2.

---

## Run it yourself

**Requirements:** Ubuntu 24.04 (native or WSL2), ROS 2 Jazzy, Gazebo, TurtleBot3 packages.

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz 'ros-jazzy-turtlebot3*'
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
source ~/.bashrc
```

**Terminal 1: simulation**
```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

**Terminal 2: controller** (argument = safe distance in meters)
```bash
python3 obstacle_avoider_v3.py 0.7     # or obstacle_avoider_v2.py / obstacle_avoider.py (v1)
```

**Terminal 3: evaluation** (120 s run, appended to `~/results.csv`)
```bash
python3 metrics.py 120 v3_safe0.7
```

**Optional: visualization**
```bash
rviz2 --ros-args -p use_sim_time:=true
# Fixed Frame: odom · Add → By topic → /scan → LaserScan · Add → RobotModel (/robot_description)
```

**Regenerate the chart**
```bash
python3 plot_results.py
```

---

## Repository layout

```
obstacle_avoider.py      # v1: reactive controller (decides from the current scan only)
obstacle_avoider_v2.py   # v2: + state machine, direction commitment, hysteresis
obstacle_avoider_v3.py   # v3: + robot-width corridor check instead of a cone
metrics.py               # evaluator: distance, near-collisions, clearance, stuck time, switches
results.csv              # all measured runs
plot_results.py          # builds comparison.png from results.csv
comparison.png           # v1 vs v2 vs v3 chart
demo.gif                 # demo recording (Gazebo + RViz)
```
