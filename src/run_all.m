function results = run_all(quick)
%RUN_ALL Plan, simulate and compare energy / time / weighted / SoH-proxy / baseline.
%   results = RUN_ALL()       two missions, N = 25 nodes
%   results = RUN_ALL(true)   quick smoke run: first mission only, N = 15
%
%   Output lines (machine readable):
%     RESULT_HEADER,...           column names
%     RESULT,<mission>,<method>,...  one line per run, all values computed in this run
%     ERROR,<mission>,<method>,<message>  if a run fails (the loop continues)
%   planned_Wh and planned_SoC: trajectory_energy on the planned rotor speeds
%   (same evaluator for optimizer and baseline). sim_Wh and sim_SoC: closed-loop
%   Simulink model over [0, Tf]. arrival_s: Simulink, |p - goal| < 0.5 m for good.
%   Figures and results.csv go to <repo>/results.

if nargin < 1, quick = false; end
here = fileparts(mfilename('fullpath'));
root = fullfile(here, '..');
addpath(here);
resDir = fullfile(root, 'results');
if ~exist(resDir, 'dir'), mkdir(resDir); end

p = quad_params();
build_sim_model(fullfile(root, 'models'));
addpath(fullfile(root, 'models'));

missions = struct('name', {'hop50', 'climb100'}, ...
    'p0', {[0; 0; 10], [0; 0; 10]}, ...
    'pf', {[50; 0; 10], [100; 0; 30]}, ...
    'soc0', {0.95, 0.95});
N = 25;
if quick
    missions = missions(1);
    N = 15;
end
% baseline: min-snap at the energy plan's Tf (may exceed the 35 deg tilt bound the optimizer obeys)
% baseline_feasible: min-snap slowed in 0.1 s steps until its planned tilt is within 35 deg (fair comparison)
method_list = {'energy', 'time', 'weighted', 'energy_soh', 'baseline', 'baseline_feasible'};
tilt_plan = deg2rad(35);

hdr = 'mission,method,Tf_s,planned_Wh,planned_SoC,sim_Wh,sim_SoC,arrival_s,track_rms_m,peak_C,exitflag,solve_s,plan_tilt_deg';
fprintf('RESULT_HEADER,%s\n', hdr);
csvFile = fullfile(resDir, 'results.csv');
fid = fopen(csvFile, 'w');
fprintf(fid, '%s\n', hdr);

results = struct([]);
for im = 1:numel(missions)
    m = missions(im);
    runs = struct([]);
    Tf_energy = [];
    for k = 1:numel(method_list)
        meth = method_list{k};
        try
            tic;
            switch meth
                case 'baseline_feasible'
                    if isempty(Tf_energy)
                        error('run_all:noTf', 'energy run failed, no Tf for the baseline');
                    end
                    Tb = Tf_energy;
                    b = plan_baseline(m, Tb, p);
                    while max(acos(cos(b.X(7, :)).*cos(b.X(8, :)))) > tilt_plan && Tb < 10*Tf_energy
                        Tb = Tb + 0.1;
                        b = plan_baseline(m, Tb, p);
                    end
                    rr.t = b.t; rr.U = b.U; rr.Tf = b.Tf; rr.ref = b.ref;
                    rr.X = b.X; rr.energy = b.energy; rr.exitflag = NaN;
                case 'baseline'
                    if isempty(Tf_energy)
                        error('run_all:noTf', 'energy run failed, no Tf for the baseline');
                    end
                    b = plan_baseline(m, Tf_energy, p);
                    rr.t = b.t; rr.U = b.U; rr.Tf = b.Tf; rr.ref = b.ref;
                    rr.X = b.X; rr.energy = b.energy; rr.exitflag = NaN;
                otherwise
                    opts = struct('N', N);
                    if ~quick, opts.max_iter = 1500; opts.max_fevals = 1e6; end
                    switch meth
                        case 'energy_soh'
                            opts.objective = 'energy';
                            opts.soh_cap_C = 3.5;
                        otherwise
                            opts.objective = meth;
                    end
                    sol = plan_min_energy(m, p, opts);
                    A = quad_dynamics(sol.X(1:12, :), sol.U, p);
                    rr.t = sol.t; rr.U = sol.U; rr.Tf = sol.Tf;
                    rr.ref = make_reference(sol.t, sol.X(1:3, :), sol.X(4:6, :), A(4:6, :), 0.01);
                    % From Workspace holds its LAST sample after Tf. The final node's control is not
                    % forced to hover, so its acceleration can be nonzero; holding it as feedforward
                    % parks the drone off the goal. Append a rest sample (goal, zero v and a).
                    rr.ref(end + 1, :) = [rr.ref(end, 1) + 0.01, m.pf(:).', zeros(1, 6)];
                    rr.X = sol.X; rr.energy = sol.energy; rr.exitflag = sol.exitflag;
                    if strcmp(meth, 'energy'), Tf_energy = sol.Tf; end
            end
            rr.solve_s = toc;
            x0 = [m.p0; zeros(9, 1)];
            rr.sim = simulate_run(rr.ref, x0, m.soc0, rr.Tf, m.pf);
            rr.method = meth;
            rr.plan_tilt_deg = rad2deg(max(acos(cos(rr.X(7, :)).*cos(rr.X(8, :)))));  % total tilt
            line = sprintf('%s,%s,%.3f,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f,%.3f,%d,%.1f,%.1f', ...
                m.name, meth, rr.Tf, rr.energy.E_Wh, rr.energy.soc_final, ...
                rr.sim.E_Wh_Tf, rr.sim.soc_Tf, rr.sim.arrival_s, rr.sim.rms_m, ...
                rr.energy.C_peak, rr.exitflag, rr.solve_s, rr.plan_tilt_deg);
            fprintf('RESULT,%s\n', line);
            fprintf(fid, '%s\n', line);
            if isempty(runs), runs = rr; else, runs(end + 1) = rr; end %#ok<AGROW>
        catch err
            fprintf('ERROR,%s,%s,%s\n', m.name, meth, strrep(err.message, newline, ' '));
            if ~isempty(err.stack)
                fprintf('ERROR_AT,%s,%s,%s line %d\n', m.name, meth, err.stack(1).name, err.stack(1).line);
            end
        end
        clear rr
    end
    results(im).mission = m; %#ok<AGROW>
    results(im).runs = runs;
    if ~isempty(runs)
        save(fullfile(resDir, sprintf('%s_runs.mat', m.name)), 'runs', 'm');
        try
            save_figures(m, runs, resDir);
        catch err
            % MATLAB Online in a hidden browser cannot render graphics; keep the numbers, redo figures later
            fprintf('WARN_FIG,%s,%s\n', m.name, strrep(err.message, newline, ' '));
        end
    end
end
fclose(fid);
fprintf('run_all: wrote %s\n', csvFile);
end

function save_figures(m, runs, resDir)
names = {runs.method};

f = figure('Visible', 'off');
hold on; grid on;
for k = 1:numel(runs)
    X = runs(k).sim.X;
    plot3(X(:, 1), X(:, 2), X(:, 3), 'LineWidth', 1.5);
end
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]'); view(3);
legend(names, 'Interpreter', 'none', 'Location', 'best');
title(sprintf('%s: simulated paths', m.name), 'Interpreter', 'none');
exportgraphics(f, fullfile(resDir, sprintf('%s_paths.png', m.name)), 'Resolution', 150);
close(f);

f = figure('Visible', 'off');
subplot(2, 1, 1); hold on; grid on;
for k = 1:numel(runs)
    plot(runs(k).energy.t, runs(k).energy.P, 'LineWidth', 1.2);
end
ylabel('battery power [W]');
legend(names, 'Interpreter', 'none', 'Location', 'best');
title(sprintf('%s: planned power and SoC', m.name), 'Interpreter', 'none');
subplot(2, 1, 2); hold on; grid on;
for k = 1:numel(runs)
    plot(runs(k).energy.t, runs(k).energy.soc, 'LineWidth', 1.2);
end
xlabel('t [s]'); ylabel('SoC [-]');
exportgraphics(f, fullfile(resDir, sprintf('%s_power_soc.png', m.name)), 'Resolution', 150);
close(f);

ie = find(strcmp(names, 'energy'), 1);
if ~isempty(ie)
    f = figure('Visible', 'off');
    plot(runs(ie).t, sqrt(runs(ie).U).', '-o', 'LineWidth', 1.2); grid on;
    xlabel('t [s]'); ylabel('rotor speed [rad/s]');
    legend({'w1', 'w2', 'w3', 'w4'}, 'Location', 'best');
    title(sprintf('%s: min-energy rotor speed references', m.name), 'Interpreter', 'none');
    exportgraphics(f, fullfile(resDir, sprintf('%s_rotor_speeds.png', m.name)), 'Resolution', 150);
    close(f);
end
end
