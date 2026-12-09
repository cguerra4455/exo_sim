# exo_sim

A simulated knee exoskeleton for running, written in C++17 as a ROS 2 Jazzy package. The knee follows a real runner's measured knee motion, with the runner's muscles and the exo's motor sharing the work. Simulation only, no hardware.

**Headline result:** with a realistic 24 N·m knee actuator providing 20% of the needed torque, the runner's peak knee muscle torque drops from 94 to 75 N·m (about 20%) while the knee still tracks the recorded running motion to within 0.06 degrees RMS.

## How it works

```
                 /knee/state  (angle, velocity, simulated time)
        +------------------------------+------------------------+
        |                              |                        |
        v                              v                        |
 +-------------+               +---------------+           +------+
 | runner_node |               | controller    |           | knee |
 | (muscles)   |               | (the exo)     |           | node |
 +-------------+               +---------------+           +------+
        |  /knee/human_torque          |  /knee/torque        ^  ^
        +------------------------------+----------------------+--+
                          the knee adds the two torques
```

![ROS 2 node graph from rqt_graph](docs/rqt_graph.png)

- **knee_node** simulates the shank and foot swinging about the knee: inertia, damping and gravity, stepped at 1 kHz. Every 10 ms it applies the latest torques and publishes a `sensor_msgs/JointState` stamped with the simulated time.
- **runner_node** is the runner's muscles. It computes the torque the knee needs to follow the recorded motion (inverse dynamics of the leg model) and supplies `(1 - assist_ratio)` of it.
- **controller_node** is the exo. It supplies `assist_ratio` of the needed torque as feedforward, adds a PID correction for any tracking error, and clamps the total to the motor's torque limit, with anti-windup.
- A **safety layer** sits between the controller and the motor: near either end of the knee's safe range (5 to 120 degrees) it blocks torque that would push the knee further that way, and if the knee ever leaves that range it latches a safety stop with zero torque until restart. The fault check arms after a 1 s start-up grace period. The simulated knee also has hard stops at 0 (straight) and 140 degrees.
- The controller only sees the published knee state, never the physics. That is what made it possible to swap the simulated knee for a **Gazebo** model (below) without changing the runner or the controller; real hardware would plug in the same way.

## Real data and real values

| What | Value | Source |
|---|---|---|
| Knee motion | right knee flexion of runner 022 (175 cm, 70.9 kg, no injury history) at 2.5, 3.5 and 4.5 m/s | Fukuchi et al. 2017 public running dataset |
| Stride time | 0.742, 0.700 and 0.654 s | mean cadence at each speed in the same study |
| Leg inertia about the knee | 0.4425 kg·m² (shank + foot) | Dempster body-segment table as adapted by Winter |
| Gravity term | 11.06 N·m × sin(knee angle) | same segment table |
| Knee damping | 0.08 N·m·s/rad | swing-phase range 0.02 to 0.14 (van der Kooij et al. 2022) |
| Motor torque limit | 24 N·m | peak of a partial-assist knee actuator (Zhu et al. 2021) |

All values are in `config/params.yaml` with their derivations, and the dataset files and citation are in `data/`.

## Results

Tracking error is RMS over the run after start-up. Peak muscle torque is the runner's share; peak exo torque is the motor's.

**1. PID alone cannot drive a running leg with a realistic motor**

| Setup | RMS tracking error | Peak exo torque |
|---|---|---|
| PID only, torque limit 300 N·m | 4.09 deg | 103.6 N·m |
| PID only, torque limit 24 N·m | about 41.6 deg | 24.0 N·m (always at the limit) |

Just moving the leg along the recorded path takes up to about 94 N·m. A 24 N·m motor on its own falls out of step with the stride and even drives the knee past straight (hyperextension), which a real device must never do.

**2. Runner and exo sharing the work (24 N·m motor)**

| Exo share | Runner's peak muscle torque | Peak exo torque | Exo at its limit | RMS tracking error |
|---|---|---|---|---|
| 20% | 75.4 N·m | 22.3 N·m | 0% of the time | 0.06 deg |
| 40% | 56.6 N·m | 24.0 N·m | 26% of the time | 1.2 deg |

At 20% the motor delivers its full share and the runner's peak torque falls by about 20%. At 40% the motor runs out of torque a quarter of the time and tracking suffers, so this actuator's useful assist level is roughly 20 to 30%.

![Recorded run at 20% exo share](docs/assist20.png)

At 40% the motor sits on its 24 N·m limit at every peak and the knee lags at the start of each stance phase:

![Recorded run at 40% exo share](docs/assist40.png)

**3. Faster running needs more torque than the motor can share**

| Speed | Torque needed (peak) | Exo share | Runner's peak | Exo peak | Exo at its limit | RMS error |
|---|---|---|---|---|---|---|
| 2.5 m/s | 94 N·m | 20% | 75.4 N·m | 22.3 N·m | 0% | 0.05 deg |
| 3.5 m/s | 104 N·m | 20% | 83.1 N·m | 23.5 N·m | 0% | 0.06 deg |
| 4.5 m/s | 128 N·m | 20% | 102.4 N·m | 24.0 N·m | 2% | 0.10 deg |
| 4.5 m/s | 128 N·m | 15% | 108.8 N·m | 22.2 N·m | 0% | 0.07 deg |

From 2.5 to 4.5 m/s the peak knee torque rises by about 36%. A fixed 24 N·m motor covers 20% of it comfortably at 2.5 m/s, only just at 3.5 m/s, and starts hitting its limit at 4.5 m/s, where 15% is the share it can sustain. A real device would scale its assist with speed, or need a stronger motor for fast running.

**4. Safety stop**

With the runner's muscles switched off (`assist_ratio: 1.0`), the 24 N·m motor alone cannot carry the leg. Before the safety layer, an exo-only run with this motor drove the knee as far as 23 degrees past straight. Now the controller detects the knee leaving its safe range and shuts off instead:

```
[ERROR] [controller]: SAFETY STOP at t = 1.52 s: knee at 1.0 deg is outside the safe range. Exo torque is now 0 until restart.
````

The leg then hangs straight against its joint stop, and the exo applies no torque for the rest of the run. With the runner active (the normal 20% case) the knee stays between 12 and 89 degrees and the safety layer never intervenes.

A bug found along the way: the first version of the fault check armed as soon as the knee entered the safe range. In one 4.5 m/s run the runner node happened to connect a moment before the controller, the knee swung into range and back out during start-up, and the exo stopped itself 0.13 s after launch with nothing actually wrong. Because it depended on which node connected first, it only happened on some launches. The fix is a 1 s grace period, counted from the controller's first message, before the fault check can arm; a unit test covers it.

**5. The same controller driving a leg in Gazebo**

![The leg in Gazebo](docs/gazebo_leg.png)

`ros2 launch exo_sim exo_sim.launch.py sim:=gazebo` replaces `knee_node` with a leg in Gazebo Harmonic (`worlds/knee_leg.sdf`), built from the same runner 022 values: mass, center of mass, inertia, damping and joint stops. A `ros_gz` bridge carries the knee's joint state out of Gazebo and the torque command in, and a small adapter node (`gz_knee_node`) turns them into the same `/knee/state` and torque topics as before. The runner and controller nodes are unchanged.

- **Model check:** with a constant 5 N·m on the knee, Gazebo's leg settled at 0.469565 rad, exactly the hand calculation (5 = m·g·d·sin θ) with Gazebo's default gravity of 9.8 m/s². The world now sets gravity to 9.81 m/s² to match the rest of the project.
- **Closed loop at 2.5 m/s, 20% exo share:** 0.03 deg RMS tracking error, 22.9 N·m peak exo torque (never at the 24 N·m limit) and 75.4 N·m peak muscle torque, holding steady over several minutes of running. This agrees with the project's own knee model (0.05 deg, 22.3 N·m, 75.4 N·m).

**6. Earlier stage: sine-wave target with placeholder units** (`hello_node`)

![Simulated knee following a sine-wave target](docs/tracking.png)

Before the real data, the knee followed a 0 to 60 degree sine wave with made-up inertia and torque units. That stage is where the PID, the torque limit and anti-windup were developed and tested (1.19 deg RMS; turning off the D term let a slowly decaying oscillation appear).

## Code layout

```
include/exo_sim/pid_controller.hpp   PID with optional feedforward, output limit and anti-windup
include/exo_sim/knee_plant.hpp       Knee model: inertia, damping, gravity; also inverse dynamics
include/exo_sim/gait_trajectory.hpp  Loads one gait cycle from the dataset; angle, velocity, acceleration
include/exo_sim/safety_limits.hpp    Exo safety layer: blocks torque near the limits, latched safety stop
src/knee_node.cpp                    ROS 2 node: the simulated knee
src/runner_node.cpp                  ROS 2 node: the runner's muscles
src/controller_node.cpp              ROS 2 node: the exo controller
src/gz_knee_node.cpp                 ROS 2 node: connects the Gazebo leg to the same topics as knee_node
worlds/knee_leg.sdf                  Gazebo world: runner 022's shank and foot on a knee joint
src/hello_node.cpp, knee_sim_node.cpp  Earlier single-program versions (sine-wave target)
launch/exo_sim.launch.py             Starts the three nodes with config/params.yaml
config/params.yaml                   All model values, gains and limits, with sources
data/                                Fukuchi et al. 2017 files used (CC BY 4.0) and citation
test/                                4 test programs, 29 tests: PID, knee model, gait data, safety
scripts/plot_results.py              Plots hello_node's CSV output
```

## Build and run

Requires Ubuntu 24.04 and ROS 2 Jazzy (and Gazebo Harmonic with `ros_gz` for the Gazebo option).

```bash
cd ~/ros2_ws/src
git clone https://github.com/cguerra4455/exo_sim.git
cd ~/ros2_ws
colcon build --packages-select exo_sim
source install/setup.bash

# Unit tests
./build/exo_sim/test_pid
./build/exo_sim/test_knee_plant
./build/exo_sim/test_gait_trajectory
./build/exo_sim/test_safety_limits

# Run the runner + exo simulation (Ctrl+C to stop)
ros2 launch exo_sim exo_sim.launch.py

# Other speeds and exo shares, for this run only (no rebuild needed)
ros2 launch exo_sim exo_sim.launch.py speed:=4.5 assist_ratio:=0.15
ros2 launch exo_sim exo_sim.launch.py --show-args

# The same system with the leg simulated in Gazebo (needs Gazebo Harmonic and ros_gz)
ros2 launch exo_sim exo_sim.launch.py sim:=gazebo
```

## Limitations

- The thigh is held still and there is no ground contact, so this is a knee exo on a test stand following a running motion, not a full running leg. Knee loads during stance are therefore not modeled.
- The runner is idealized: the muscles deliver exactly the needed torque with perfect timing, no reflexes and no fatigue.
- The safety layer watches only the knee angle. A real device would also check joint velocity, motor current and sensor faults, and would have hardware stops.
- Stride time is the study's average, not runner 022's own cadence.

## Next steps

- Record runs with `ros2 bag` and plot the knee angle and both torques over a stride.
- Give the runner's muscles feedback (reflexes) so they can make up for a saturated motor.
- Scale the exo's share with running speed, and add the ankle.
- In Gazebo, swing the thigh along runner 022's recorded hip angle so the whole leg moves as in running.

## References

- Fukuchi RK, Fukuchi CA, Duarte M (2017). A public dataset of running biomechanics and the effects of running speed on lower extremity kinematics and kinetics. *PeerJ* 5:e3298.
- Winter DA (2009). *Biomechanics and Motor Control of Human Movement*, 4th ed. Wiley.
- van der Kooij H et al. (2022). Identification of hip and knee joint impedance during the swing phase of walking. *IEEE Transactions on Neural Systems and Rehabilitation Engineering*.
- Zhu H, Nesler C, Divekar N, Peddinti V, Gregg RD (2021). Design principles for compact, backdrivable actuation in partial-assist powered knee orthoses. *IEEE/ASME Transactions on Mechatronics*.

## Author

Christopher Guerra, M.S. Mechanical Engineering, Carnegie Mellon University
[LinkedIn](https://www.linkedin.com/in/christophergguerra/)
