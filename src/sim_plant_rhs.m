function xdot = sim_plant_rhs(x, u)
%SIM_PLANT_RHS Plant right-hand side for the Simulink MATLAB Function block (extrinsic call).
%   Uses exactly the same quad_dynamics as the optimizer. u = rotor speeds squared.
persistent p
if isempty(p), p = quad_params(); end
xdot = quad_dynamics(double(x(:)), double(u(:)), p);
xdot = xdot(:);
end
