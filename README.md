# TME 441 Milestone 3: Object Manipulation

**Team:** Team 8 [Doody Cycle]
**Members:** [Dani Cortez], [Diandra Rodriguez], [Mitchell Thornton]

## Solution
Our robot finds a 3" cardboard cube placed 5-50 cm in front of it, picks it up,
drives with it, and flips it 90 degrees so a new face is on top.

- **Approach:** the robot drives straight toward the cube using a PI wheel-speed
  controller with encoder sync, and stops when the ultrasonic sensor reads the
  cube between the jaws.
- **Gripper:** a 3D-printed two-jaw gripper. One SG90 servo drives a pair of
  meshed gears so the jaws close symmetrically on the cube.
- **Lift:** a 28BYJ-48 stepper winds a rope that tilts the arm back on a hinge,
  lifting the cube off the floor.
- **Flip:** a second 28BYJ-48 stepper rotates the whole gripper 90 degrees about
  a horizontal axis.
- After driving forward and back with the cube lifted, the robot flips it,
  lowers it, backs away while opening the jaws, and returns the arm to its
  starting position.

## Files
- `tme441-milestone-3.ino`: settings and the main step-by-step sequence
- `motor_control.h`: motor pins, encoders, PI speed controller
- `sensors.ino`: ultrasonic range sensor
- `navigation.ino`: approach the cube
- `driving.ino`: drive a set distance, back away while releasing
- `arm.ino`: gripper, lift, and flip moves
