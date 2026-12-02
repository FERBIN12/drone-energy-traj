function u = sim_controller(r, x)
%SIM_CONTROLLER Cascaded PD tracking controller (extrinsic call from Simulink).
%   r : 9x1 reference [p_ref; v_ref; a_ref] (a_ref acts as acceleration feedforward)
%   x : 12x1 plant state
%   u : 4x1 rotor speeds squared, clamped to [u_min, u_max]
%   Outer loop: a_cmd = a_ref + Kp*(p_ref - p) + Kd*(v_ref - v), thrust vector
%   f = m*(a_cmd + g) + drag compensation, desired roll/pitch from its direction
%   (yaw reference 0). Inner loop: attitude PD on Euler angles with body-rate damping.
persistent p
if isempty(p), p = quad_params(); end
r = double(r(:)); x = double(x(:));
c = p.ctrl;
pr = r(1:3); vr = r(4:6); ar = r(7:9);
pos = x(1:3); vel = x(4:6); eul = x(7:9); om = x(10:12);

acmd = ar + c.Kp_pos.*(pr - pos) + c.Kd_pos.*(vr - vel);
f = p.m*(acmd + [0; 0; p.g]) + p.kd*norm(vel)*vel;
f(3) = max(f(3), 0.1*p.m*p.g);

psi_d = 0;
fx = cos(psi_d)*f(1) + sin(psi_d)*f(2);
fy = -sin(psi_d)*f(1) + cos(psi_d)*f(2);
th_d = atan2(fx, f(3));
phi_d = atan2(-fy, sqrt(fx^2 + f(3)^2));
th_d = min(max(th_d, -c.tilt_max), c.tilt_max);
phi_d = min(max(phi_d, -c.tilt_max), c.tilt_max);

phi = eul(1); th = eul(2); psi = eul(3);
b3 = [cos(phi)*sin(th)*cos(psi) + sin(phi)*sin(psi);
      cos(phi)*sin(th)*sin(psi) - sin(phi)*cos(psi);
      cos(phi)*cos(th)];
T = max(f.'*b3, 0);

e = [phi_d; th_d; psi_d] - eul;
e(3) = atan2(sin(e(3)), cos(e(3)));
tau = p.Jdiag .* (c.Kp_att.*e - c.Kd_att.*om);

u = p.Minv * [T; tau];
u = min(max(u, p.u_min), p.u_max);
u = u(:);
end
