# Energy-Optimal Trajectory Planning for Multirotor Drones

MathWorks Global Student Challenge 2026 entry, challenge project #237 (Drones). #GlobalStudentChallenge2026

## Problem
Battery-powered multirotors have short endurance. Given a start and a goal point (both at rest), find a trajectory and
the rotor-speed references that move the drone with the least battery energy, subject to the vehicle dynamics, rotor
speed limits and a state-of-charge (SoC) floor. Advanced items: arrival time in the objective, and a battery
state-of-health (SoH) aware constraint.

## Approach
- **Model** (`src/quad_params.m`, `src/quad_dynamics.m`, `src/rotor_power.m`, `src/battery_step.m`): 6-DOF rigid-body
  quadrotor (Euler angles, static rotor thrust/torque, lumped quadratic drag), steady-state BLDC motor
  (I = Q/Kt + I0, V = Ke*w + I*R) with ESC efficiency, 4S LiPo internal-resistance battery with an OCV-vs-SoC table.
  Parameters are representative of a 1.5 kg class quadrotor, not measured on a specific airframe.
- **Optimization** (`src/plan_min_energy.m`): trapezoidal direct collocation solved with `fmincon` (Optimization
  Toolbox). Decision variables are the 12 vehicle states + SoC and the four rotor speeds squared at N nodes, plus the
  final time. Objectives: `energy`, `time` (free final time), `weighted` (energy + lambda * time). SoH-aware variant:
  a cap on battery C-rate at every node, used as a PROXY for battery stress (not an ageing model).
- **Baseline** (`src/plan_baseline.m`): minimum-snap straight-line trajectory with the same final time, rotor speeds
  from differential flatness, energy scored with the SAME evaluator (`src/trajectory_energy.m`).
- **Simulink validation** (`src/build_sim_model.m`): the closed-loop model `drone_energy_sim` is built by script
  (From Workspace reference, cascaded PD controller, plant and battery in MATLAB Function blocks calling the same
  model code, energy and SoC integrators, To Workspace logging). Every optimized reference is flown in closed loop.

## How MATLAB, Simulink and generative AI were used
- MATLAB + Optimization Toolbox: models, collocation, `fmincon`, unit tests (`matlab.unittest`), figures.
- Simulink: programmatic closed-loop model for validation of each planned trajectory.
- Generative AI: the code in this repository was written with Claude Code, an AI coding agent, directed by Ferbin.
  MATLAB Copilot use: TBD (to be filled in after real use).

## Repository structure
```
src/      model, planner, baseline, Simulink builder, run_all
tests/    matlab.unittest tests
models/   generated Simulink model (drone_energy_sim.slx)
results/  figures and results.csv written by run_all
```

## Results
TBD from run_all.m output.

## How to run (MATLAB Online or desktop, from the repo root)
```matlab
addpath('src')
results = runtests('tests')
run_all
```

## License
MIT, see LICENSE.

## Credits
- MathWorks Excellence in Innovation project #237 brief and background material.
- Suggested reading: Schacht-Rodriguez, R. et al. (2018), Path planning generation algorithm for a class of UAV
  multirotor based on state of health of lithium polymer battery, Journal of Intelligent and Robotic Systems 91(1), 115-131.
