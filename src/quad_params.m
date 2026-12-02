function p = quad_params()
%QUAD_PARAMS Parameters of a representative ~1.5 kg quadrotor, BLDC motors and 4S LiPo.
%   p = QUAD_PARAMS() returns a struct used by every other function in src/.
%
%   All values are REPRESENTATIVE of a 450-550 mm class quadrotor with
%   10 inch propellers, 920 Kv motors and a 4S 5000 mAh LiPo. They are typical
%   catalog / textbook orders of magnitude, NOT measurements of a specific
%   airframe. Sources are given per block as generic references.
%
%   Frame convention: world frame z axis points UP (ENU-like), body z axis
%   along total thrust. Euler angles ZYX (yaw psi, pitch theta, roll phi).
%   Rotor layout "plus": rotor 1 on +x, 2 on +y, 3 on -x, 4 on -y.
%   Rotors 1 and 3 react torque in -z, rotors 2 and 4 in +z.

%% Airframe
p.g = 9.81;                 % m/s^2
p.m = 1.5;                  % kg, all-up mass (frame + 4 motors + 4S 5 Ah pack)
% Diagonal inertia, kg m^2. Order 1e-2 is typical for 450-550 mm frames of
% this mass (quadrotor modeling literature, e.g. identification papers on
% F450-class frames report 1e-2 to 5e-2).
p.Jdiag = [0.029; 0.029; 0.055];
p.L = 0.225;                % m, rotor arm length (450 mm diagonal frame)

%% Rotor aerodynamics (static thrust model T = kT*w^2, Q = kQ*w^2)
% Orders of magnitude consistent with public propeller performance tables
% for 10x4.5 class propellers (about 3.8 N and 0.06 N m near 5000 rpm).
p.kT = 1.2e-5;              % N/(rad/s)^2
p.kQ = 2.0e-7;              % N m/(rad/s)^2
p.w_max = 950;              % rad/s (about 9070 rpm), loaded max on 4S with 920 Kv
p.w_min = 120;              % rad/s, idle floor (keeps rotors spinning, keeps sqrt smooth)

% Lumped quadratic airframe drag F = -kd*|v|*v (0.5*rho*Cd*A with
% rho = 1.225, Cd ~ 1, A ~ 0.05 m^2). Isotropic simplification.
p.kd = 0.03;                % N/(m/s)^2

%% BLDC motor + ESC (steady-state DC motor model)
% 2212/2216 class 920 Kv outrunner, typical manufacturer datasheet values.
motor.Kv_rpm_per_V = 920;
motor.Ke = 60/(2*pi*motor.Kv_rpm_per_V);   % V/(rad/s), back-EMF constant
motor.Kt = motor.Ke;                       % N m/A, equal to Ke in SI units
motor.R = 0.10;                            % ohm, winding resistance
motor.I0 = 0.5;                            % A, no-load current
motor.eta_esc = 0.90;                      % ESC efficiency (typical 0.85 to 0.95)
p.motor = motor;

%% Battery: 4S LiPo, internal-resistance (Rint) model
% Capacity and resistance typical of 4S 5000 mAh packs (about 5 to 8 mOhm per
% cell). OCV-vs-SoC is a generic LiPo discharge curve per cell (3.27 V empty,
% 4.20 V full), scaled by 4 cells in series.
batt.cells_series = 4;
batt.capacity_Ah = 5.0;
batt.R_int = 0.030;                        % ohm, whole pack
batt.soc_tab = [0 0.05 0.10 0.20 0.30 0.40 0.50 0.60 0.70 0.80 0.90 1.00];
cell_ocv     = [3.27 3.50 3.61 3.69 3.73 3.77 3.81 3.86 3.92 4.00 4.08 4.20];
batt.ocv_tab = batt.cells_series * cell_ocv;   % V
batt.C_rate_cont = 25;                     % C, typical label continuous rating
p.batt = batt;

%% Derived quantities
p.u_max = p.w_max^2;        % controls are rotor speed SQUARED, (rad/s)^2
p.u_min = p.w_min^2;
kT = p.kT; kQ = p.kQ; L = p.L;
% [total thrust; tau_x; tau_y; tau_z] = M * u, u = [w1^2; w2^2; w3^2; w4^2]
p.M = [ kT     kT     kT     kT;
        0      L*kT   0     -L*kT;
       -L*kT   0      L*kT   0;
       -kQ     kQ    -kQ     kQ];
p.Minv = p.M \ eye(4);
p.u_hover = p.m*p.g/(4*p.kT);
p.w_hover = sqrt(p.u_hover);

%% Simulink tracking controller gains (cascaded PD)
ctrl.Kp_pos = [4; 4; 6];          % 1/s^2
ctrl.Kd_pos = [3; 3; 4];          % 1/s
ctrl.Kp_att = [100; 100; 25];     % 1/s^2
ctrl.Kd_att = [20; 20; 10];       % 1/s
% Controller tilt limit is ABOVE the planner's 35 deg state bound: a plan that
% rides the 35 deg bound leaves the tracking loop no tilt authority for
% feedback if both are equal (12-02 diagnosis: 35/35 gave RMS errors of meters).
ctrl.tilt_max = deg2rad(50);      % rad
p.ctrl = ctrl;
end
