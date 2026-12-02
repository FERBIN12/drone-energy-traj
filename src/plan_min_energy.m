function sol = plan_min_energy(mission, p, opts)
%PLAN_MIN_ENERGY Trapezoidal direct-collocation trajectory optimization with fmincon.
%   sol = PLAN_MIN_ENERGY(mission, p, opts)
%   mission : struct p0 (3x1), pf (3x1), soc0 (0..1). Start and goal at rest, yaw 0.
%   p       : quad_params()
%   opts fields (all optional):
%     objective  'energy' | 'time' | 'weighted'        (default 'energy')
%     N          number of collocation nodes            (default 25)
%     Tf         fixed final time, s ([] = free)        (default [])
%     Tbounds    [Tmin Tmax] when free, s               (default [2 120])
%     T_guess    initial guess of Tf, s                 (default max(5, 2*sqrt(dist)))
%     lambda     weight on time for 'weighted', Wh/s    (default 0.02)
%     soc_floor  SoC lower bound at every node          (default 0.20)
%     soh_cap_C  battery C-rate cap at every node, [] = off. This is a PROXY
%                for state of health: high C-rate accelerates LiPo ageing, so
%                capping peak current limits stress. It is not an ageing model.
%     v_max (20 m/s), tilt_max (35 deg), rate_max (6 rad/s)
%     algorithm 'sqp' (default) or 'interior-point'; display ('final')
%     max_iter (500), max_fevals (3e5)
%
%   Decision vector z = [X(:); S(:); T]
%     X : 13 x N states [pos; vel; phi; theta; psi; omega; soc]
%     S : 4 x N scaled controls, S = w^2 / w_max^2 (rotor speed squared)
%     T : final time
%   Constraints: trapezoidal defects of 6-DOF dynamics + SoC dynamics
%   (soc_dot = -I/(3600*Ah), I from the Rint battery and the motor power
%   model), rotor-speed bounds, endpoint rest states (as equal bounds),
%   SoC >= floor, optional C-rate cap.
%   Energy = integral of OCV*I (energy leaving the cells), trapezoid rule.
%
%   sol fields: t, X, U, w, Tf, E_Wh (collocation), E_eval_Wh (re-evaluated
%   with trajectory_energy on a 10 ms grid), soc_final, exitflag, output,
%   max_defect, endpoint_err, objective, energy (trajectory_energy result).

if nargin < 3, opts = struct(); end
if ~isfield(mission, 'soc0'), mission.soc0 = 1.0; end
opts = fill_defaults(opts, mission);
N = opts.N; nx = 13; nu = 4;
nX = nx*N; nU = nu*N; nz = nX + nU + 1;

%% Bounds
xlb = [-1e4; -1e4; 0.5; -opts.v_max*ones(3, 1); -opts.tilt_max; -opts.tilt_max; -pi; ...
       -opts.rate_max*ones(3, 1); opts.soc_floor];
xub = [ 1e4;  1e4; 1e4;  opts.v_max*ones(3, 1);  opts.tilt_max;  opts.tilt_max;  pi; ...
        opts.rate_max*ones(3, 1); 1];
XLB = repmat(xlb, 1, N); XUB = repmat(xub, 1, N);
rest0 = [mission.p0(:); zeros(9, 1)];
restf = [mission.pf(:); zeros(9, 1)];
XLB(1:12, 1) = rest0; XUB(1:12, 1) = rest0;
XLB(1:12, N) = restf; XUB(1:12, N) = restf;
XLB(13, 1) = mission.soc0; XUB(13, 1) = mission.soc0;
SLB = (p.u_min/p.u_max) * ones(nu, N);
SUB = ones(nu, N);
if isempty(opts.Tf)
    Tlb = opts.Tbounds(1); Tub = opts.Tbounds(2);
else
    Tlb = opts.Tf; Tub = opts.Tf;
end
lb = [XLB(:); SLB(:); Tlb];
ub = [XUB(:); SUB(:); Tub];

%% Initial guess from the minimum-snap baseline
Tg = opts.T_guess;
base = plan_baseline(mission, Tg, p, 201);
tn = linspace(0, Tg, N);
X0 = interp1(base.t(:), base.X.', tn(:), 'linear').';
U0 = interp1(base.t(:), base.U.', tn(:), 'linear').';
soc0g = interp1(base.energy.t(:), base.energy.soc(:), tn(:), 'linear').';
z0 = [reshape([X0; soc0g], [], 1); reshape(U0 ./ p.u_max, [], 1); Tg];
z0 = min(max(z0, lb), ub);
if numel(z0) ~= nz
    error('plan_min_energy:size', 'initial guess has %d entries, expected %d', numel(z0), nz);
end

%% Solve
objfun = @(z) objective_fn(z, N, p, opts);
confun = @(z) constraints_fn(z, N, p, opts);
fopts = optimoptions('fmincon', ...
    'Algorithm', opts.algorithm, ...
    'Display', opts.display, ...
    'MaxIterations', opts.max_iter, ...
    'MaxFunctionEvaluations', opts.max_fevals, ...
    'ConstraintTolerance', 1e-6, ...
    'OptimalityTolerance', 1e-4, ...
    'StepTolerance', 1e-10);
[z, fval, exitflag, output] = fmincon(objfun, z0, [], [], [], [], lb, ub, confun, fopts);

%% Pack results
[X, U, T] = unpack(z, N, p);
[~, Pc, I] = aug_dynamics(X, U, p);
h = T/(N - 1);
[~, ceq] = constraints_fn(z, N, p, opts);

sol.objective = opts.objective;
sol.opts = opts;
sol.t = linspace(0, T, N);
sol.X = X;
sol.U = U;
sol.w = sqrt(U);
sol.Tf = T;
sol.fval = fval;
sol.E_Wh = h*sum(Pc(1:N-1) + Pc(2:N))/2/3600;
sol.I_nodes = I;
sol.soc_final = X(13, N);
sol.exitflag = exitflag;
sol.output = output;
sol.max_defect = max(abs(ceq));
sol.endpoint_err = max([abs(X(1:12, 1) - rest0); abs(X(1:12, N) - restf)]);
sol.energy = trajectory_energy(sol.t, U, p, mission.soc0);
sol.E_eval_Wh = sol.energy.E_Wh;
end

%% ---------------------------------------------------------------------
function [X, U, T] = unpack(z, N, p)
nX = 13*N; nU = 4*N;
X = reshape(z(1:nX), 13, N);
U = reshape(z(nX+1:nX+nU), 4, N) .* p.u_max;
T = z(end);
end

function [F, Pc, I] = aug_dynamics(X, U, p)
% 13-state dynamics: 12 mechanical states + SoC; Pc = OCV*I (W) at each node
fm = quad_dynamics(X(1:12, :), U, p);
P = rotor_power(sqrt(max(U, 0)), p);
[~, ~, I, ocv] = battery_step(X(13, :), P, 0, p.batt);
socdot = -I ./ (3600*p.batt.capacity_Ah);
F = [fm; socdot];
Pc = ocv .* I;
end

function J = objective_fn(z, N, p, opts)
[X, U, T] = unpack(z, N, p);
switch opts.objective
    case 'time'
        J = T;
    case 'energy'
        J = energy_wh(X, U, T, N, p);
    case 'weighted'
        J = energy_wh(X, U, T, N, p) + opts.lambda*T;
end
end

function E = energy_wh(X, U, T, N, p)
[~, Pc] = aug_dynamics(X, U, p);
h = T/(N - 1);
E = h*sum(Pc(1:N-1) + Pc(2:N))/2/3600;
end

function [c, ceq] = constraints_fn(z, N, p, opts)
[X, U, T] = unpack(z, N, p);
[F, ~, I] = aug_dynamics(X, U, p);
h = T/(N - 1);
D = X(:, 2:N) - X(:, 1:N-1) - 0.5*h*(F(:, 1:N-1) + F(:, 2:N));
D(13, :) = 100*D(13, :);              % SoC defects are tiny; scale them up
ceq = D(:);
% Total tilt (angle between body z and world z) within tilt_max at every node.
% The per-axis bounds on phi and theta alone allow up to ~47 deg when both are at 35 deg.
c = (cos(opts.tilt_max) - cos(X(7, :)).*cos(X(8, :))).';
if ~isempty(opts.soh_cap_C)
    Imax = opts.soh_cap_C * p.batt.capacity_Ah;
    c = [c; I(:) ./ Imax - 1];
end
end

function opts = fill_defaults(opts, mission)
dist = norm(mission.pf(:) - mission.p0(:));
def = struct('objective', 'energy', 'N', 25, 'Tf', [], 'Tbounds', [2 120], ...
    'T_guess', [], 'lambda', 0.02, 'soc_floor', 0.20, 'soh_cap_C', [], ...
    'v_max', 20, 'tilt_max', deg2rad(35), 'rate_max', 6, 'algorithm', 'sqp', ...
    'display', 'final', 'max_iter', 500, 'max_fevals', 3e5);
names = fieldnames(def);
for k = 1:numel(names)
    if ~isfield(opts, names{k})
        opts.(names{k}) = def.(names{k});
    end
end
opts.objective = validatestring(opts.objective, {'energy', 'time', 'weighted'});
if isempty(opts.T_guess)
    if isempty(opts.Tf)
        opts.T_guess = max(5, 2*sqrt(dist));
    else
        opts.T_guess = opts.Tf;
    end
end
if ~isempty(opts.Tf)
    opts.T_guess = opts.Tf;
end
end
