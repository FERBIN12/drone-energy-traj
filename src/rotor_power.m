function [P, Im, Vm] = rotor_power(w, p)
%ROTOR_POWER Electrical power drawn at the battery terminals by the 4 rotors.
%   [P, Im, Vm] = ROTOR_POWER(w, p)
%   w  : 4 x N rotor speeds in rad/s (ROWS = rotors, columns = time samples)
%   P  : 1 x N total electrical power at the battery terminals, W (ESC loss included)
%   Im : 4 x N motor currents, A
%   Vm : 4 x N motor terminal voltages, V
%
%   Steady-state DC motor model per rotor:
%     Q  = kQ*w^2            aerodynamic shaft torque
%     I  = Q/Kt + I0         motor current
%     V  = Ke*w + I*R        motor voltage (back-EMF + resistive drop)
%     Pm = V*I               motor electrical power
%     P  = sum(Pm)/eta_esc
%   Rotor acceleration torque (J_rotor*dw/dt) is neglected.

if size(w, 1) ~= 4
    error('rotor_power:shape', 'w must be 4 x N (rows = rotors), got %d x %d', size(w, 1), size(w, 2));
end
w = abs(w);
mo = p.motor;
Q = p.kQ * w.^2;
Im = Q ./ mo.Kt + mo.I0;
Vm = mo.Ke .* w + Im .* mo.R;
P = sum(Vm .* Im, 1) ./ mo.eta_esc;
end
