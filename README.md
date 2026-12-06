# Energy-Optimal Trajectory Planning for Multirotor Drones

MathWorks Global Student Challenge 2026 entry, challenge project #237 (Drones). #GlobalStudentChallenge2026

Demo video (3:22): https://youtu.be/3r7xSnqKFjU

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
  MATLAB Copilot (Copilot Chat in MATLAB Online) was used on 2026-12-02 to explain the planner's nonlinear
  constraints and draft a unit test for the total-tilt limit. Its explanation matched the code; its test did not run
  as written (it referenced an undefined `hop50`), so we fixed the mission line and kept it as
  `hop50RespectsTotalTilt`. Verbatim session: `docs/genai/matlab_copilot_1202.md`.

## Repository structure
```
src/      model, planner, baseline, Simulink builder, run_all
tests/    matlab.unittest tests
models/   generated Simulink model (drone_energy_sim.slx)
results/  figures and results.csv written by run_all
```

## Results
All numbers below come from one `run_all` run in MATLAB Online (2026-12-02, commit with the total-tilt constraint),
closed-loop in the Simulink model `drone_energy_sim` (same plant as the planner, cascaded PD tracking controller).
Energy = battery chemical energy over the planned flight time. N = 25 collocation nodes, every fmincon run exitflag 1,
unit tests 7/7 passed (2026-12-02, after adding the Copilot-drafted tilt test). The model parameters are representative of a 1.5 kg quadrotor with a 4S 5 Ah pack, not a
measured airframe, so the numbers compare methods inside this model; they are not flight-test results.

| Mission | Method | Flight time (s) | Sim energy (Wh) | Tracking RMS (m) | Peak C-rate | Planned max total tilt (deg) |
|---|---|---|---|---|---|---|
| hop50 (50 m level) | energy-optimal | 6.04 | 0.398 | 0.22 | 4.75 | 35.0 |
| hop50 | energy + battery C-rate cap 3.5C | 6.17 | 0.399 | 0.22 | 3.50 | 35.0 |
| hop50 | time-optimal | 5.11 | 0.504 | 0.53 | 12.64 | 35.0 |
| hop50 | min-snap, same flight time | 6.04 | 0.464 | 0.40 | 4.77 | 52.3 (breaks the 35 deg limit) |
| hop50 | min-snap, slowed until tilt <= 35 deg | 8.24 | 0.482 | 0.14 | 3.02 | 34.8 |
| climb100 (100 m, +20 m) | energy-optimal | 9.26 | 0.639 | 0.19 | 5.13 | 35.0 |
| climb100 | energy + C-rate cap 3.5C | 9.43 | 0.644 | 0.17 | 3.50 | 35.0 |
| climb100 | time-optimal | 7.59 | 0.831 | 0.29 | 12.61 | 35.0 |
| climb100 | min-snap, same flight time | 9.26 | 0.766 | 0.21 | 6.44 | 48.9 (breaks the 35 deg limit) |
| climb100 | min-snap, slowed until tilt <= 35 deg | 12.56 | 0.786 | 0.09 | 3.81 | 34.8 |

Against the fair baseline (min-snap held to the same 35 deg tilt limit) the energy-optimal plan uses
**17.5 % less energy on hop50 and 18.7 % less on climb100**. Against min-snap at the same flight time (which needs
49 to 52 deg of tilt) it is 14.3 % / 16.6 % less. Capping the battery C-rate at 3.5C costs only 0.2 % / 0.7 % more
energy. Full table: `results/results.csv` after running `run_all`.

On climb100 the time-optimal plan climbs past the goal altitude (planned peak 39.5 m at 5.4 s, goal 30 m) and comes
back down to arrive at 7.59 s. That is the optimizer's own choice under the 35 deg tilt limit, not a tracking error:
the Simulink run follows it (simulated peak 39.5 m) and stays within 0.53 m of the goal after arrival. The
energy-optimal plan never goes above 30.0 m.

What we got wrong on the way (kept here on purpose):
- The first run reported -21.8 % against a min-snap baseline that needed 53 deg of tilt, with tracking errors of
  1.75 to 13 m. The controller's tilt limit was equal to the planner's 35 deg bound, which left no tilt for feedback.
  The controller limit is now 50 deg, and the baseline is slowed until it respects the planner's limit.
- The planner first bounded roll and pitch separately (each within 35 deg), so a plan could tilt on both axes and
  exceed 35 deg in total; the climb100 time-optimal plan swung about 6 m sideways. It now has a total-tilt
  constraint cos(roll)cos(pitch) >= cos(35 deg) at every node.
- The reference block held the last planned acceleration after arrival, which parked the drone off the goal;
  a rest sample is now appended.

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
