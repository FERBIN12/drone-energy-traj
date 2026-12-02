function base = plan_baseline(mission, Tf, p, M)
%PLAN_BASELINE Rest-to-rest minimum-snap straight line, rotor speeds by differential flatness.
%   base = PLAN_BASELINE(mission, Tf, p, M)
%   mission : struct with p0 (3x1), pf (3x1), soc0
%   Tf      : final time, s (use the optimized plan's Tf for a fair comparison)
%   M       : number of samples (default 401)
%
%   Path: p(t) = p0 + (pf - p0)*s(tau), tau = t/Tf, with the 7th order
%   polynomial s = 35tau^4 - 84tau^5 + 70tau^6 - 20tau^7, which is the
%   minimum-snap solution for zero velocity, acceleration and jerk at both ends.
%   Yaw is held at 0. Rotor speeds come from the SAME model as the planner:
%   thrust vector from m*a + g + drag, attitude from its direction, body rates
%   and torques by numerical differentiation, then the inverse mixer.
%   Energy is evaluated with trajectory_energy (same function as the optimizer).

if nargin < 4 || isempty(M), M = 401; end
if ~isfield(mission, 'soc0'), mission.soc0 = 1.0; end
t = linspace(0, Tf, M);
tau = t ./ Tf;
d = mission.pf(:) - mission.p0(:);

s   = 35*tau.^4 - 84*tau.^5 + 70*tau.^6 - 20*tau.^7;
sd  = (140*tau.^3 - 420*tau.^4 + 420*tau.^5 - 140*tau.^6) ./ Tf;
sdd = (420*tau.^2 - 1680*tau.^3 + 2100*tau.^4 - 840*tau.^5) ./ Tf^2;

pos = mission.p0(:) + d .* s;
vel = d .* sd;
acc = d .* sdd;

sp = sqrt(sum(vel.^2, 1) + 1e-6);
f = p.m .* acc + p.kd .* (vel .* sp);
f(3, :) = f(3, :) + p.m*p.g;
TT = sqrt(sum(f.^2, 1));
b3 = f ./ TT;

phi = asin(min(max(-b3(2, :), -1), 1));
th = atan2(b3(1, :), b3(3, :));
psi = zeros(1, M);

dt = t(2) - t(1);
phid = gradient(phi, dt);
thd = gradient(th, dt);
psid = zeros(1, M);
om = [phid - psid.*sin(th);
      thd.*cos(phi) + psid.*sin(phi).*cos(th);
     -thd.*sin(phi) + psid.*cos(phi).*cos(th)];
omd = [gradient(om(1, :), dt); gradient(om(2, :), dt); gradient(om(3, :), dt)];

J = p.Jdiag;
tq = [J(1).*omd(1, :) + (J(3) - J(2)).*om(2, :).*om(3, :);
      J(2).*omd(2, :) + (J(1) - J(3)).*om(1, :).*om(3, :);
      J(3).*omd(3, :) + (J(2) - J(1)).*om(1, :).*om(2, :)];

U = p.Minv * [TT; tq];
base.n_clipped = nnz(U < p.u_min | U > p.u_max);
U = min(max(U, p.u_min), p.u_max);

base.t = t;
base.X = [pos; vel; phi; th; psi; om];
base.U = U;
base.w = sqrt(U);
base.Tf = Tf;
base.ref = [t(:), pos.', vel.', acc.'];     % Simulink reference [t p v a]
en = trajectory_energy(t, U, p, mission.soc0);
base.energy = en;
base.E_Wh = en.E_Wh;
base.soc_final = en.soc_final;
base.method = 'baseline_minsnap';
end
