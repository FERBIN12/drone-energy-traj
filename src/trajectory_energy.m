function res = trajectory_energy(t, U, p, soc0, dt)
%TRAJECTORY_ENERGY Battery energy of a rotor-speed-squared profile (shared, fair evaluator).
%   res = TRAJECTORY_ENERGY(t, U, p, soc0, dt)
%   t  : 1 x K sample times (increasing), s
%   U  : 4 x K rotor speeds squared, (rad/s)^2, linearly interpolated between samples
%   soc0 : initial SoC (0..1); dt : evaluation step, s (default 0.01)
%   res fields: t, P (terminal power W), I (A), Pchem (OCV*I, W), soc,
%               E_Wh (energy taken from the cells, includes I^2*R_int loss),
%               soc_final, I_peak, C_peak
%   Both the optimized plans and the baseline are scored with THIS function.

if nargin < 5 || isempty(dt), dt = 0.01; end
t = t(:).';
T = t(end) - t(1);
M = max(2, ceil(T/dt) + 1);
tt = linspace(t(1), t(end), M);
h = tt(2) - tt(1);
Ui = interp1(t(:), U.', tt(:), 'linear').';     % 4 x M
P = rotor_power(sqrt(max(Ui, 0)), p);           % 1 x M

soc = zeros(1, M); I = zeros(1, M); Pc = zeros(1, M);
soc(1) = soc0;
for k = 1:M
    [sn, ~, Ik, ocv] = battery_step(soc(k), P(k), h, p.batt);
    I(k) = Ik;
    Pc(k) = ocv * Ik;
    if k < M, soc(k + 1) = sn; end
end

res.t = tt;
res.P = P;
res.I = I;
res.Pchem = Pc;
res.soc = soc;
res.E_Wh = h * sum(Pc(1:M-1)) / 3600;   % forward Euler, consistent with the SoC update
res.soc_final = soc(M);
res.I_peak = max(I);
res.C_peak = res.I_peak / p.batt.capacity_Ah;
end
