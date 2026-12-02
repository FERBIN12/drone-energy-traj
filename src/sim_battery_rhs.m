function [Pchem, socdot] = sim_battery_rhs(u, soc)
%SIM_BATTERY_RHS Battery energy rate and SoC rate for the Simulink model (extrinsic call).
%   u : 4x1 rotor speeds squared; soc : scalar.
%   Pchem = OCV*I (W, energy leaving the cells), socdot = -I/(3600*Ah).
%   Same rotor_power + battery_step as the planner and trajectory_energy.
persistent p
if isempty(p), p = quad_params(); end
P = rotor_power(sqrt(max(double(u(:)), 0)), p);
[~, ~, I, ocv] = battery_step(double(soc), P, 0, p.batt);
Pchem = ocv * I;
socdot = -I / (3600*p.batt.capacity_Ah);
end
