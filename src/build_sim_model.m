function mdlFile = build_sim_model(outDir)
%BUILD_SIM_MODEL Programmatically build the closed-loop Simulink model drone_energy_sim.
%   mdlFile = BUILD_SIM_MODEL(outDir)   (default outDir = <repo>/models)
%
%   Blocks (basic Simulink library only):
%     Ref        From Workspace, variable ref_data = [t p(3) v(3) a(3)], holds final value
%     Controller MATLAB Function -> sim_controller (cascaded PD), output u = w^2 (4)
%     Plant      MATLAB Function -> sim_plant_rhs (same quad_dynamics as the planner)
%     StateInt   Integrator (12 states), initial condition x0_sim
%     Battery    MATLAB Function -> sim_battery_rhs, outputs OCV*I (W) and dSoC/dt
%     EnergyInt  Integrator -> energy in J;  SocInt Integrator, initial condition soc0_sim
%     To Workspace: x_log, u_log, P_log, E_log, soc_log (Structure With Time)
%   Variables ref_data, x0_sim, soc0_sim are provided with
%   Simulink.SimulationInput/setVariable (see simulate_run.m).
%   Solver: ode4 fixed step 5 ms.

mdl = 'drone_energy_sim';
if nargin < 1 || isempty(outDir)
    outDir = fullfile(fileparts(mfilename('fullpath')), '..', 'models');
end
if ~exist(outDir, 'dir'), mkdir(outDir); end
mdlFile = fullfile(outDir, [mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(mdlFile, 'file'), delete(mdlFile); end

new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step');
set_param(mdl, 'Solver', 'ode4');
set_param(mdl, 'FixedStep', '0.005');
set_param(mdl, 'StopTime', '10');

lib_fw  = 'simulink/Sources/From Workspace';
lib_fcn = 'simulink/User-Defined Functions/MATLAB Function';
lib_int = 'simulink/Continuous/Integrator';
lib_tw  = 'simulink/Sinks/To Workspace';

add_block(lib_fw, [mdl '/Ref'], 'Position', [40 100 140 140]);
set_param([mdl '/Ref'], 'VariableName', 'ref_data', 'Interpolate', 'on');
try
    set_param([mdl '/Ref'], 'OutputAfterFinalValue', 'Holding final value');
catch err
    warning('build_sim_model:fw', 'Could not set OutputAfterFinalValue: %s', err.message);
end

add_block(lib_fcn, [mdl '/Controller'], 'Position', [220 90 340 170]);
set_mlfb_script([mdl '/Controller'], strjoin({ ...
    'function u = ctrl(r, x)', ...
    'coder.extrinsic(''sim_controller'');', ...
    'u = zeros(4,1);', ...
    'u = sim_controller(r, x);', ...
    'end'}, newline));

add_block(lib_fcn, [mdl '/Plant'], 'Position', [420 90 540 170]);
set_mlfb_script([mdl '/Plant'], strjoin({ ...
    'function xdot = plant(x, u)', ...
    'coder.extrinsic(''sim_plant_rhs'');', ...
    'xdot = zeros(12,1);', ...
    'xdot = sim_plant_rhs(x, u);', ...
    'end'}, newline));

add_block(lib_int, [mdl '/StateInt'], 'Position', [600 110 640 150]);
set_param([mdl '/StateInt'], 'InitialCondition', 'x0_sim');

add_block(lib_fcn, [mdl '/Battery'], 'Position', [420 250 540 330]);
set_mlfb_script([mdl '/Battery'], strjoin({ ...
    'function [Pchem, socdot] = batt(u, soc)', ...
    'coder.extrinsic(''sim_battery_rhs'');', ...
    'Pchem = 0;', ...
    'socdot = 0;', ...
    '[Pchem, socdot] = sim_battery_rhs(u, soc);', ...
    'end'}, newline));

add_block(lib_int, [mdl '/EnergyInt'], 'Position', [600 250 640 290]);
set_param([mdl '/EnergyInt'], 'InitialCondition', '0');
add_block(lib_int, [mdl '/SocInt'], 'Position', [600 320 640 360]);
set_param([mdl '/SocInt'], 'InitialCondition', 'soc0_sim');

sinks = {'ToX', 'x_log', [720 110 800 150];
         'ToU', 'u_log', [420 20 500 60];
         'ToP', 'P_log', [720 190 800 230];
         'ToE', 'E_log', [720 250 800 290];
         'ToSoc', 'soc_log', [720 320 800 360]};
for k = 1:size(sinks, 1)
    blk = [mdl '/' sinks{k, 1}];
    add_block(lib_tw, blk, 'Position', sinks{k, 3});
    set_param(blk, 'VariableName', sinks{k, 2}, 'SaveFormat', 'Structure With Time');
end

al = @(src, dst) add_line(mdl, src, dst, 'autorouting', 'on');
al('Ref/1', 'Controller/1');
al('StateInt/1', 'Controller/2');
al('StateInt/1', 'Plant/1');
al('StateInt/1', 'ToX/1');
al('Controller/1', 'Plant/2');
al('Controller/1', 'Battery/1');
al('Controller/1', 'ToU/1');
al('Plant/1', 'StateInt/1');
al('Battery/1', 'EnergyInt/1');
al('Battery/1', 'ToP/1');
al('Battery/2', 'SocInt/1');
al('EnergyInt/1', 'ToE/1');
al('SocInt/1', 'Battery/2');
al('SocInt/1', 'ToSoc/1');

save_system(mdl, mdlFile);
fprintf('build_sim_model: saved %s\n', mdlFile);
end

function set_mlfb_script(blk, code)
% Set MATLAB Function block code. R2022a+ API first, Stateflow API as fallback.
try
    cfg = get_param(blk, 'MATLABFunctionConfiguration');
    cfg.FunctionScript = code;
catch err1
    try
        rt = sfroot;
        ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
        ch.Script = code;
    catch err2
        error('build_sim_model:mlfb', 'Could not set code of %s: %s | %s', blk, err1.message, err2.message);
    end
end
end
