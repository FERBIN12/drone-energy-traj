function S = simulate_run(ref, x0, soc0, Tf, pf, hold_s)
%SIMULATE_RUN Simulate one reference in drone_energy_sim and compute metrics.
%   S = SIMULATE_RUN(ref, x0, soc0, Tf, pf, hold_s)
%   ref : M x 10 [t p v a]; x0 : 12x1 initial state; soc0 : initial SoC
%   Tf  : planned arrival time, s; pf : 3x1 goal; hold_s : extra sim time (default 5)
%   S fields: t, X (Mx12), E_J, soc, E_Wh_Tf (energy over [0, Tf]),
%             soc_Tf, rms_m (position RMS error over [0, Tf]),
%             arrival_s (first time after which |p - pf| < 0.5 m for the rest of the run, NaN if never)
if nargin < 6 || isempty(hold_s), hold_s = 5; end
mdl = 'drone_energy_sim';
if ~bdIsLoaded(mdl), load_system(mdl); end
in = Simulink.SimulationInput(mdl);
in = in.setVariable('ref_data', ref);
in = in.setVariable('x0_sim', x0(:));
in = in.setVariable('soc0_sim', soc0);
in = in.setModelParameter('StopTime', num2str(Tf + hold_s));
out = sim(in);

[tx, X] = logged(out.x_log);
[tE, E] = logged(out.E_log);
[ts, soc] = logged(out.soc_log);

S.t = tx; S.X = X; S.E_J = E; S.tE = tE; S.soc = soc; S.tsoc = ts;
S.E_Wh_Tf = interp1(tE, E(:, 1), min(Tf, tE(end))) / 3600;
S.soc_Tf = interp1(ts, soc(:, 1), min(Tf, ts(end)));
mask = tx <= Tf;
pr = interp1(ref(:, 1), ref(:, 2:4), tx(mask), 'linear', 'extrap');
err = X(mask, 1:3) - pr;
S.rms_m = sqrt(mean(sum(err.^2, 2)));
dgoal = sqrt(sum((X(:, 1:3) - pf(:).').^2, 2));
outside = find(dgoal >= 0.5, 1, 'last');
if isempty(outside)
    S.arrival_s = tx(1);
elseif outside == numel(tx)
    S.arrival_s = NaN;
else
    S.arrival_s = tx(outside + 1);
end
end

function [t, v] = logged(s)
% Structure With Time -> time column and M x n values (handles n x 1 x M logs)
t = s.time(:);
v = s.signals.values;
if ndims(v) == 3
    v = reshape(v, [], size(v, 3)).';
end
if size(v, 1) ~= numel(t) && size(v, 2) == numel(t)
    v = v.';
end
end
