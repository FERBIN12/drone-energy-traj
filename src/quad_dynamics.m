function xdot = quad_dynamics(x, u, p)
%QUAD_DYNAMICS Rigid-body 6-DOF quadrotor dynamics, vectorized over columns.
%   xdot = QUAD_DYNAMICS(x, u, p)
%   x : 12 x N state [pos(3); vel(3); phi; theta; psi; omega_body(3)]
%   u : 4 x N rotor speeds SQUARED, (rad/s)^2
%   xdot : 12 x N
%
%   Model and simplifications (stated honestly):
%   - Rigid body, Euler angles ZYX, diagonal inertia, world z up.
%   - Rotor thrust and torque are static functions of w^2 (kT, kQ); rotor speed
%     is treated as an instantaneous input (motor/rotor lag neglected).
%   - Drag is a lumped isotropic quadratic force -kd*|v|*v; no blade flapping,
%     induced drag, ground effect or translational lift.
%   - Euler-rate kinematics are singular at theta = +-90 deg; the planner bounds
%     tilt well below that.

TT = p.M(1, :) * u;          % 1 x N total thrust
tau = p.M(2:4, :) * u;       % 3 x N body torques

v = x(4:6, :);
phi = x(7, :); th = x(8, :); psi = x(9, :);
om = x(10:12, :);

% Third column of R = Rz(psi)*Ry(theta)*Rx(phi): thrust direction in world
b3 = [cos(phi).*sin(th).*cos(psi) + sin(phi).*sin(psi);
      cos(phi).*sin(th).*sin(psi) - sin(phi).*cos(psi);
      cos(phi).*cos(th)];

sp = sqrt(sum(v.^2, 1) + 1e-6);          % smooth |v|
acc = b3 .* (TT ./ p.m) - (p.kd/p.m) .* (v .* sp);
acc(3, :) = acc(3, :) - p.g;

% Euler angle rates from body rates
pq = om(1, :); qq = om(2, :); rq = om(3, :);
phid = pq + sin(phi).*tan(th).*qq + cos(phi).*tan(th).*rq;
thd = cos(phi).*qq - sin(phi).*rq;
psid = (sin(phi).*qq + cos(phi).*rq) ./ cos(th);

% Euler rotation equations, diagonal inertia
J = p.Jdiag;
omd = [(tau(1, :) - (J(3) - J(2)).*qq.*rq) ./ J(1);
       (tau(2, :) - (J(1) - J(3)).*pq.*rq) ./ J(2);
       (tau(3, :) - (J(2) - J(1)).*pq.*qq) ./ J(3)];

xdot = [v; acc; phid; thd; psid; omd];
end
