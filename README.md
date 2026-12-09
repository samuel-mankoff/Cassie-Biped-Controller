# Cassie Biped Balance Controller (MATLAB)

A standing-balance controller for the Agility Robotics Cassie biped, simulated with full rigid-body dynamics in MATLAB. The controller keeps the robot upright while a sustained external force pushes on the torso.

Course project, UC Berkeley (feedback control of legged robots). The simulator, robot model and helper functions were provided by the course; my work is the controller in `cassie/studentController.m` and its parameters in `cassie/studentParams.m`.

## Controller

1. **Desired body wrench.** PD feedback on center-of-mass position/velocity and torso orientation/angular velocity (rotation-matrix error) gives a desired force and moment about the COM, with gravity compensation.
2. **Contact-force QP.** `quadprog` distributes forces across the four foot contact points (heel and toe of each foot) so that they produce the desired wrench. Constraints: unilateral contact (positive normal force) and linearized friction cones (mu = 0.8). The cost adds a small regularizer and penalizes pitch moments at each foot.
3. **Joint torques.** Contact forces map to joint torques through the contact Jacobians (tau = -J^T F), summed with a joint-space PD term that holds the nominal posture. If the QP fails, a fixed nominal force distribution is used as a fallback.

## Running

```matlab
cd cassie
startup      % adds paths
run_cassie   % simulates 5 s with the external push, plots COM, orientation and joint states, animates
```

Requires MATLAB with the Optimization Toolbox (`quadprog`).

## Layout

```
cassie/studentController.m   my controller (wrench PD + contact-force QP + joint PD)
cassie/studentParams.m       controller parameters
cassie/run_cassie.m          simulation entry point (course-provided)
cassie/other_functions/      dynamics, external push, fall detection (course-provided)
cassie/helper_functions/     COM and foot kinematics/Jacobians (course-provided)
Libraries/                   Featherstone spatial_v2 and Cassie model files
```

### Cassie coordinate system

Base DOFs: `q(1:3)` x, y, z; `q(4:6)` yaw, pitch, roll.
Joints: `q(7:8)` hip abduction (L, R); `q(9:10)` hip rotation; `q(11:12)` hip flexion; `q(13:14)` knee; `q(15:16)` knee spring (constrained to 0); `q(17:18)` ankle (constrained to the knee).
