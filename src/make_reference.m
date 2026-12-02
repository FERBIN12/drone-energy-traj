function ref = make_reference(tn, P, V, A, dt)
%MAKE_REFERENCE Dense Simulink reference [t p v a] from collocation nodes.
%   ref = MAKE_REFERENCE(tn, P, V, A, dt)
%   tn : 1xN uniform node times; P, V, A : 3xN position, velocity, acceleration
%   Position: cubic Hermite with (P, V); velocity: cubic Hermite with (V, A);
%   acceleration: linear. ref is M x 10, first column time (From Workspace format).
if nargin < 5 || isempty(dt), dt = 0.01; end
N = numel(tn);
h = tn(2) - tn(1);
M = max(2, ceil((tn(end) - tn(1))/dt) + 1);
tt = linspace(tn(1), tn(end), M);
k = floor((tt - tn(1))/h) + 1;
k = min(max(k, 1), N - 1);
s = (tt - tn(k))/h;
h00 = 2*s.^3 - 3*s.^2 + 1;
h10 = s.^3 - 2*s.^2 + s;
h01 = -2*s.^3 + 3*s.^2;
h11 = s.^3 - s.^2;
pp = P(:, k).*h00 + h*V(:, k).*h10 + P(:, k+1).*h01 + h*V(:, k+1).*h11;
vv = V(:, k).*h00 + h*A(:, k).*h10 + V(:, k+1).*h01 + h*A(:, k+1).*h11;
aa = A(:, k).*(1 - s) + A(:, k+1).*s;
ref = [tt(:), pp.', vv.', aa.'];
end
