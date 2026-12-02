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
All numbers below come from one `run_all` run in MATLAB Online (2026-12-02, commit 75d9652),
closed-loop in the Simulink model `drone_energy_sim` (same plant as the planner, cascaded PD tracking controller).
Energy = battery chemical energy over the planned flight time. N = 25 collocation nodes, every fmincon run exitflag 1.
The model parameters are representative of a 1.5 kg quadrotor with a 4S 5 Ah pack, not a measured airframe,
so the numbers compare methods inside this model; they are not flight-test results.

| Mission | Method | Flight time (s) | Sim energy (Wh) | Tracking RMS (m) | Peak C-rate | Planned max tilt (deg) |
|---|---|---|---|---|---|---|
| hop50 (50 m level) | energy-optimal | 5.91 | 0.397 | 0.26 | 4.56 | 35.0 |
| hop50 | energy + battery C-rate cap 3.5C | 6.05 | 0.398 | 0.23 | 3.50 | 35.0 |
| hop50 | time-optimal | 4.38 | 0.529 | 0.43 | 12.61 | 35.0 |
| hop50 | min-snap, same flight time | 5.91 | 0.469 | 0.57 | 5.00 | 53.6 (breaks the 35 deg limit) |
| hop50 | min-snap, slowed until tilt <= 35 deg | 8.31 | 0.484 | 0.14 | 3.00 | 34.4 |
| climb100 (100 m, +20 m) | energy-optimal | 9.07 | 0.636 | 0.20 | 5.19 | 35.0 |
| climb100 | energy + C-rate cap 3.5C | 9.41 | 0.644 | 0.17 | 3.50 | 35.0 |
| climb100 | time-optimal | 6.71 | 0.910 | 1.44 | 12.65 | 35.0 |
| climb100 | min-snap, same flight time | 9.07 | 0.772 | 0.22 | 6.74 | 49.8 (breaks the 35 deg limit) |
| climb100 | min-snap, slowed until tilt <= 35 deg | 12.57 | 0.786 | 0.09 | 3.80 | 34.8 |

Against the fair baseline (min-snap that respects the same 35 deg tilt limit) the energy-optimal plan uses
**18.0 % less energy on hop50 and 19.1 % less on climb100**. Capping the battery C-rate at 3.5C costs only
0.1 % / 1.2 % more energy. Full table: `results/results.csv` after running `run_all`.

What we got wrong on the way (kept here on purpose): the first run reported -21.8 % against a min-snap baseline that
needed 53 deg of tilt, and tracking errors of 1.75 to 13 m. The cause was a controller tilt limit equal to the
planner's 35 deg bound, which left no tilt for feedback. The controller limit is now 50 deg, and the baseline is
slowed until it respects the planner's limit.

Known limitation seen in the figures: the planner bounds roll and pitch separately (a box, each within 35 deg), so a
plan can tilt on both axes at once and exceed 35 deg of total tilt. The climb100 time-optimal plan uses this and swings
about 6 m sideways. A total-tilt constraint (cos(phi)cos(theta) >= cos(35 deg)) is the fix; not done yet.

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
