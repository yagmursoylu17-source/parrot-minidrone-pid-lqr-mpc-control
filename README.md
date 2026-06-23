# Parrot Minidrone PID–LQR–MPC Control Project

This repository contains a Guidance, Navigation and Control project for a Parrot Minidrone model developed in MATLAB/Simulink. The study compares PID, LQR and MPC control approaches for attitude and trajectory tracking performance.

## Project Scope

- 6-DOF minidrone model analysis
- PID controller implementation
- LQR controller design using linearized state-space model
- MPC controller implementation
- Step response and trajectory tracking comparison
- Performance evaluation using overshoot, settling time and tracking behavior

## Tools Used

- MATLAB
- Simulink
- Control System Toolbox
- Model Linearizer
- PID, LQR and MPC control methods

## Controllers

### PID Controller
A cascaded PID control structure was used as the baseline controller. The response was evaluated in terms of overshoot, settling time and tracking accuracy.

### LQR Controller
A Linear Quadratic Regulator was designed using the linearized state-space model. The controllability of the system was checked before controller implementation.

### MPC Controller
A Model Predictive Controller was implemented to improve constrained tracking performance and compare its behavior with PID and LQR.

## Results

The controller responses were compared using simulation outputs obtained from MATLAB/Simulink. The results show the differences between classical PID control and modern state-space based control strategies.

## Author

Zehra Yağmur Soylu  
Aircraft Engineering
