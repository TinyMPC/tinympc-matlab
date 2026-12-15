% Cartpole MPC Reference Constrained Example (MATLAB)
clear; close all;

% Add TinyMPC class to path

currentFile = mfilename('fullpath');
[scriptPath, ~, ~] = fileparts(currentFile);
repoRoot = fileparts(scriptPath);
addpath(fullfile(repoRoot, 'src'));
addpath(fullfile(repoRoot, 'build'));

% Cartpole system matrices
A = [1.0, 0.01, 0.0, 0.0;
     0.0, 1.0, 0.039, 0.0;
     0.0, 0.0, 1.002, 0.01;
     0.0, 0.0, 0.458, 1.002];
B = [0.0; 0.02; 0.0; 0.067];
Q = diag([10.0, 1, 10, 1]);
R = diag([1.0]);
% At 100 Hz, look ahead half a second to account for the force limit.
N = 50;

% Constraint bounds
u_min = -0.45;
u_max = 0.45;

% Create solver
solver = TinyMPC();

% Setup solver
solver.setup(A, B, Q, R, N, 'max_iter', 1000);

% Set bounds explicitly 
solver.set_bound_constraints([], [], u_min, u_max);

% Set reference trajectory (goal must be another equilibrium position)
x_ref = repmat([1.0; 0; 0; 0], 1, N);  % 4x20 matrix
solver.set_x_ref(x_ref);

% Set initial condition
x0 = [0.5; 0; 0; 0];

% Simulation loop
Nsim = 980;
xs = zeros(Nsim, 4);
us = zeros(Nsim, 1);

for i = 1:Nsim
    solver.set_x0(x0);
    status = solver.solve();
    assert(status == 0, 'Cartpole solve did not converge at step %d.', i);
    solution = solver.get_solution();
    u = solution.controls(:,1);
    x0 = A * x0 + B * u;
    xs(i,:) = x0';
    us(i) = u;
end

assert(all(us >= u_min & us <= u_max), 'Control outside the configured bounds.');
assert(norm(x0 - x_ref(:,1), inf) < 1e-2, 'Cartpole did not reach the reference.');

% Plot results
figure;
subplot(2,1,1);
plot(xs);
legend({'x (meters)', 'theta (radians)', 'x_dot (m/s)', 'theta_dot (rad/s)'}, 'Location', 'northeast');
title('cartpole trajectory over time');
grid on;

subplot(2,1,2);
plot(us);
legend({'control (Newtons)'}, 'Location', 'northeast');
xlabel('time steps (100Hz)');
grid on;
