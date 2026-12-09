# exo_sim

A simulated knee joint for a running-assist exoskeleton, controlled by a PID controller written in C++17 and built as a ROS 2 Jazzy package. Simulation only, no hardware.

![Simulated knee following a moving target](docs/tracking.png)

## What it does

- A target knee angle swings smoothly between 0 and 60 degrees every 2 seconds.
- A PID controller computes the torque needed to follow it. The output is clamped to +/-300, with anti-windup so the integral term stops growing while the output is clamped.
- A simple knee model (inertia 0.5, damping 0.8) turns that torque into motion. The loop runs at 1 kHz for 5 seconds.
- The program prints `time,angle,torque,target` as CSV and reports the RMS tracking error.

## Results

Tracking error is measured from t = 1 s onward, after the knee has caught up with the target.

| Configuration | RMS error | Largest error | Peak torque |
|---|---|---|---|
| **Default:** kp = 100, ki = 20, kd = 10, limit 300 | **1.19 deg** | **1.71 deg** | 191 |
| D term off (kd = 0) | 1.24 deg | 2.06 deg | 300 (hits the limit at start-up) |
| Softer gains (kp = 20, ki = 5, kd = 4) | 5.81 deg | 8.40 deg | 188 |
| Torque limit 100 | 29.60 deg | 44.95 deg | 100 (clamped 98% of the time) |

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
src/hello_node.cpp                   Main loop: target -> PID -> knee, prints CSV and RMS error
test/test_pid.cpp                    7 tests: P, I and D terms, reset, clamp, anti-windup, closed loop
test/test_knee_plant.cpp             5 tests: hand-computed step, top speed, coasting, reset
scripts/plot_results.py              Turns the CSV into the plot above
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

# Run the simulation and plot it
ros2 run exo_sim hello_node > run.csv
python3 src/exo_sim/scripts/plot_results.py run.csv tracking.png
```

## Limitations

- The knee parameters, gains and torque units are placeholders, not measured values from a real knee or motor.
- The model has no gravity, sensor noise or delay, and only one joint.
- The target is a sine wave, not a real running gait.

## Next steps

- Split the controller and knee into ROS 2 nodes that talk over topics.
- Replace the sine target with knee angles from real running gait data.
- Add an ankle joint.
- Add sensor noise and delay, and filter the derivative term.
- Drive a joint model in Gazebo.

## Author

Christopher Guerra, M.S. Mechanical Engineering, Carnegie Mellon University
[LinkedIn](https://www.linkedin.com/in/christophergguerra/)
