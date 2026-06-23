# Parrot Minidrone PID–LQR–MPC Control Project

This repository presents an academic Guidance, Navigation and Control project based on a Parrot Minidrone MATLAB/Simulink model. The main objective of this study is to examine and compare different controller structures on an existing minidrone simulation environment.

## Project Note / Attribution

This project is based on an existing open-source Parrot Minidrone MATLAB/Simulink project available on GitHub:

**Original baseline project:** `ouafi98/project-230`

The original project structure and minidrone model were used as the starting point. In this study, the main contribution was not developing the full drone model from scratch, but modifying and adapting the controller structure on the existing model.

The focus of this repository is the controller-design part of the project. PID, LQR and MPC-based approaches were studied, implemented and compared in order to observe their effects on the minidrone response.

Therefore, this repository should be considered as an academic controller-design adaptation of an existing Simulink-based minidrone project.

## Project Scope

The project includes the study of different control strategies for a Parrot Minidrone model in MATLAB/Simulink.

The main scope includes:

* Analysis of the existing Parrot Minidrone Simulink model
* Modification of the controller structure
* PID controller implementation and observation
* LQR controller design using a linearized state-space model
* MPC controller adaptation
* Comparison of controller responses
* Evaluation of simulation results using response behavior, overshoot, settling time and tracking performance

## Controllers Studied

### PID Controller

The PID controller was used as the baseline control approach. The response of the system was evaluated in terms of stability, overshoot, settling time and tracking behavior.

### LQR Controller

A Linear Quadratic Regulator was designed by using the linearized state-space representation of the system. The controllability of the system was considered before applying the LQR controller. The LQR approach was used to improve the state-feedback control behavior of the minidrone.

### MPC Controller

A Model Predictive Controller was adapted to the existing model in order to observe the response of a predictive control approach. The MPC structure was compared with PID and LQR in terms of tracking and overall system behavior.

## Tools and Software

* MATLAB
* Simulink
* Control System Toolbox
* Model Linearizer
* PID Control
* LQR Control
* Model Predictive Control

## Repository Content

This repository includes MATLAB scripts, Simulink models, result figures and project documentation related to the controller-design study.

The files are organized to show the development and comparison of PID, LQR and MPC-based controller approaches.

## Results

Simulation results were obtained in MATLAB/Simulink. The controller responses were compared using graphical outputs and performance observations.

The comparison focuses mainly on:

* Overshoot
* Settling time
* Stability behavior
* Tracking performance
* General response quality

The results show how different controller structures affect the response of the Parrot Minidrone model.

## Author

Zehra Yağmur Soylu
Aircraft Engineering
Necmettin Erbakan University

## Disclaimer

This repository was prepared for academic and educational purposes. The original minidrone model and project structure belong to the baseline open-source project. The contribution of this repository is focused on controller modification, adaptation, simulation and comparison.

## Author

Zehra Yağmur Soylu  
Aircraft Engineering
