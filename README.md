# Magnetic Levitation with Model Predictive Control

Stabilising a magnetic levitation system with constrained **Model Predictive Control** in MATLAB/Simulink, validated Software-in-the-Loop.

![MATLAB](https://img.shields.io/badge/MATLAB%2FSimulink-0076A8?style=flat-square) ![Control](https://img.shields.io/badge/Control-MPC-2dd4bf?style=flat-square)

## Overview

Magnetic levitation is open-loop unstable and nonlinear. The controller aims to:

- stabilise the levitated object at an operating point
- track changes in the reference position
- respect actuator (current/voltage) limits
- keep control effort low with a fast transient response

Tracking, control smoothness and robustness are evaluated in simulation.

## Where to start

| File | What it is |
|---|---|
| `MPC.slx`, `MPCscriptnew.m` | MPC model and script |
| `Control_Feedforward.slx`, `PreFilter_Feedforward.m` | Feedforward control |
| `pid_controller.m`, `pi_controller.m` | Baseline controllers |
| `setup_maglev_nmpc_ekf.m` | Nonlinear MPC with extended Kalman filter setup |

Needs MATLAB and Simulink with the toolboxes the models use. The hardware models also need the lab test rig.

## Licence

No open-source licence is granted. Parts of the models and templates come from university course material and belong to their original authors.
