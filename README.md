# maglev-mpc-simulink
Magnetic levitation stabilization using constrained Model Predictive Control (MPC) in MATLAB/Simulink with Software-in-the-Loop (SiL) validation.
Project Overview
This project presents the modeling, control design, and validation of a magnetic levitation (MagLev) system using a constrained Model Predictive Control (MPC) strategy implemented in MATLAB/Simulink.
Magnetic levitation systems are inherently open-loop unstable and nonlinear, requiring advanced control techniques for stabilization and precise position tracking. In this work, an MPC controller is designed to:
Stabilize the levitated object at a desired equilibrium position
Track reference position changes
Respect actuator constraints (current/voltage limits)
Minimize control effort while ensuring fast transient response
The controller is validated through a Software-in-the-Loop (SiL) simulation environment to evaluate tracking performance, control smoothness, and robustness.
