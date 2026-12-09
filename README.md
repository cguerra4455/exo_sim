# exo_sim

A simulated knee joint for a running-assist exoskeleton, controlled by a PID controller written in C++17. It runs as two ROS 2 Jazzy nodes, a knee and a controller, that talk over topics. Simulation only, no hardware.

![Simulated knee following a moving target](docs/tracking.png)

## What it does

- A target knee angle swings smoothly between 0 and 60 degrees every 2 seconds.
- A PID controller computes the torque needed to follow it. The output is clamped to +/-300, with anti-windup so the integral term stops growing while the output is clamped.
- A simple knee model (inertia 0.5, damping 0.8) turns that torque into motion, stepped at 1 kHz.
- The controller logs the knee angle, the target and the running RMS tracking error once per second.

## Architecture

```
            /knee/angle (100 Hz)
   +------+ ------------------> +------------+
   | knee |                     | controller | ---> /knee/target
   +------+ <------------------ +------------+
            /knee/torque
```

![ROS 2 node graph from rqt_graph](docs/rqt_graph.png)

- **knee_node** owns the physics. Every 10 ms it runs ten 1 ms physics steps using the latest torque it has received, then publishes the angle.
- **controller_node** owns the PID. It has no timer: it runs once for every angle message, publishes a torque straight back, and also publishes the target so it can be plotted.
- The controller never sees the knee's physics, only the measured angle, the way it would only see a sensor on real hardware. The simulated knee could be swapped for a Gazebo model or a real motor without changing the controller.
- The controller keeps time by counting angle messages rather than reading the wall clock. When Windows briefly pauses WSL (about 1 s stalls every 30 s or so in testing), the loop simply waits and the tracking error is unaffected: it held at 1.18 deg RMS over a 148 s run.

## Results

Tracking error is measured from t = 1 s onward, after the knee has caught up with the target. These runs use `hello_node`, the single-program version of the same loop, with the controller updating every 1 ms.

| Configuration | RMS error | Largest error | Peak torque |
|---|---|---|---|
| **Default:** kp = 100, ki = 20, kd = 10, limit 300 | **1.19 deg** | **1.71 deg** | 191 |
| D term off (kd = 0) | 1.24 deg | 2.06 deg | 300 (hits the limit at start-up) |
| Softer gains (kp = 20, ki = 5, kd = 4) | 5.81 deg | 8.40 deg | 188 |
| Torque limit 100 | 29.60 deg | 44.95 deg | 100 (clamped 98% of the time) |

The two-node system, with the controller updating at 100 Hz instead of 1 kHz, tracks at **1.18 deg RMS** with the default gains.

What the experiments show:

- **Gains:** the softer gains were tuned for a fixed 30 degree target. On a moving target they lag behind, and the stiffer gains cut the RMS error by about 5x.
- **D term:** turning it off barely changes the RMS error, but the largest error grows and the start-up torque jumps from 191 to the 300 limit.
- **Torque limit:** following this swing needs about 170 units of torque (about 190 at start-up). A limit of 100 cannot keep up no matter how the gains are tuned, so the limit has to be sized to the motion.

## Code layout

```
include/exo_sim/pid_controller.hpp   PidController class: gains, output limit, anti-windup
include/exo_sim/knee_plant.hpp       KneePlant class: inertia * accel = torque - damping * velocity
src/pid_controller.cpp               PID math
src/knee_plant.cpp                   Knee physics (semi-implicit Euler step)
src/knee_node.cpp                    ROS 2 node: subscribes to torque, publishes angle
src/controller_node.cpp              ROS 2 node: subscribes to angle, publishes torque and target
src/knee_sim_node.cpp                ROS 2 node: knee and PID in one program, publishes all three topics
src/hello_node.cpp                   Plain program: runs 5 s, prints CSV and RMS error (used for the results table)
launch/exo_sim.launch.py             Starts knee_node and controller_node together
test/test_pid.cpp                    7 tests: P, I and D terms, reset, clamp, anti-windup, closed loop
test/test_knee_plant.cpp             5 tests: hand-computed step, top speed, coasting, reset
scripts/plot_results.py              Turns hello_node's CSV into the plot above
```

## Build and run

Requires Ubuntu 24.04, ROS 2 Jazzy and `python3-matplotlib`.

```bash
cd ~/ros2_ws/src
git clone https://github.com/cguerra4455/exo_sim.git
cd ~/ros2_ws
colcon build --packages-select exo_sim
source install/setup.bash

# Unit tests
./build/exo_sim/test_pid
./build/exo_sim/test_knee_plant

# Run the two-node system (Ctrl+C to stop)
ros2 launch exo_sim exo_sim.launch.py

# In a second terminal, while it runs
ros2 node list
ros2 topic hz /knee/angle
rqt_graph

# Offline run and plot
ros2 run exo_sim hello_node > run.csv
python3 src/exo_sim/scripts/plot_results.py run.csv tracking.png
```

## Limitations

- The knee parameters, gains and torque units are placeholders, not measured values from a real knee or motor.
- The model has no gravity, sensor noise or delay, and only one joint.
- The target is a sine wave, not a real running gait.
- The gains are fixed in the code rather than set at launch.

## Next steps

- Make the gains and torque limit ROS 2 parameters, so they can be changed at launch without rebuilding.
- Record runs with `ros2 bag` and plot them.
- Replace the sine target with knee angles from real running gait data.
- Add an ankle joint.
- Add sensor noise and delay, and filter the derivative term.
- Drive a joint model in Gazebo.

## Author

Christopher Guerra, M.S. Mechanical Engineering, Carnegie Mellon University
[LinkedIn](https://www.linkedin.com/in/christophergguerra/)
