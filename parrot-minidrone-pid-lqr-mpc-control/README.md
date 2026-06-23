# Parrot Minidrone PID-LQR-MPC Control Project

This repository contains a Guidance, Navigation and Control (GNC) coursework project for a Parrot Minidrone model in MATLAB/Simulink. The study focuses on controller design and comparison using PID, LQR and MPC approaches.

## Project Scope

- Parrot Minidrone 6-DOF model review in MATLAB/Simulink
- LQR controller design using a linearized state-space model
- MPC controller implementation and nonlinear model attempt
- Simulation response plots for Euler angles, angular rates, states and control effort
- Comparison of classical and modern control strategies for minidrone attitude/trajectory response

## Repository Structure

```text
matlab/                         MATLAB scripts for LQR and MPC studies
simulink_models/                Modified Simulink models used for the coursework
results/                        Simulation output plots and workspace files
base_project_required_files/    Required base files from the original Parrot Minidrone project
docs/                           Original project README / notes
```

## Tools Used

- MATLAB
- Simulink
- Control System Toolbox
- Model Linearizer
- LQR and MPC control methods

## Attribution

This coursework is based on the open-source `project-230` Parrot Minidrone project by Mandela Ouafo, distributed under the MIT License. The modified models, control scripts and simulation result organization in this repository were prepared for a university GNC assignment.

## Author

Zehra Yağmur Soylu  
Aircraft Engineering
