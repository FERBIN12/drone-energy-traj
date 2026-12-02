function [soc_next, V, I, ocv] = battery_step(soc, P, dt, bp)
%BATTERY_STEP Internal-resistance (Rint) battery: current, terminal voltage, SoC update.
%   [soc_next, V, I, ocv] = BATTERY_STEP(soc, P, dt, bp)
%   soc : state of charge (0..1), scalar or array
%   P   : power demanded at the terminals, W (same size as soc, or scalar)
%   dt  : time step, s (use 0 to only get I, V, ocv)
%   bp  : battery struct (p.batt from quad_params)
%
%   Model: V = OCV(soc) - I*R, P = V*I  =>  R*I^2 - OCV*I + P = 0.
%   Smaller root, written in the cancellation-free form
%     I = 2P / (OCV + sqrt(OCV^2 - 4RP)).
%   If P exceeds the max transferable power OCV^2/(4R) the discriminant is
%   clipped to 0 (current saturates at OCV/(2R)).
%   SoC update (Coulomb counting): soc_next = soc - I*dt/(3600*capacity_Ah).

socc = min(max(soc, 0), 1);
ocv = interp1(bp.soc_tab, bp.ocv_tab, socc, 'linear');
R = bp.R_int;
disc = max(ocv.^2 - 4.*R.*P, 0);
I = 2.*P ./ (ocv + sqrt(disc));
V = ocv - I.*R;
soc_next = soc - I.*dt ./ (3600*bp.capacity_Ah);
end
