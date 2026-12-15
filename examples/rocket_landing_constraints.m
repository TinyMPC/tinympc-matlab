%% Rocket Landing with Constraints
% Based on: https://github.com/TinyMPC/TinyMPC/blob/main/examples/rocket_landing_mpc.cpp

% Add TinyMPC class to path 
currentFile = mfilename('fullpath');
[scriptPath, ~, ~] = fileparts(currentFile);
repoRoot = fileparts(scriptPath);
addpath(fullfile(repoRoot, 'src'));
addpath(fullfile(repoRoot, 'build'));

% Problem dimensions
NSTATES = 6;  % [x, y, z, vx, vy, vz] 
NINPUTS = 3;  % [thrust_x, thrust_y, thrust_z]
NHORIZON = 10;

% System dynamics (from rocket_landing_params_20hz.hpp)
A = [1.0, 0.0, 0.0, 0.05, 0.0, 0.0;
     0.0, 1.0, 0.0, 0.0, 0.05, 0.0;
     0.0, 0.0, 1.0, 0.0, 0.0, 0.05;
     0.0, 0.0, 0.0, 1.0, 0.0, 0.0;
     0.0, 0.0, 0.0, 0.0, 1.0, 0.0;
     0.0, 0.0, 0.0, 0.0, 0.0, 1.0];

B = [0.000125, 0.0, 0.0;
     0.0, 0.000125, 0.0;
     0.0, 0.0, 0.000125;
     0.005, 0.0, 0.0;
     0.0, 0.005, 0.0;
     0.0, 0.0, 0.005];

fdyn = [0.0; 0.0; -0.0122625; 0.0; 0.0; -0.4905];
Q = diag([101.0, 101.0, 101.0, 101.0, 101.0, 101.0]);  % From parameter file
R = diag([2.0, 2.0, 2.0]);  % From parameter file

% Box constraints
x_min = [-5.0; -5.0; -0.5; -10.0; -10.0; -20.0];
x_max = [5.0; 5.0; 100.0; 10.0; 10.0; 20.0];
u_min = [-10.0; -10.0; -10.0];
u_max = [105.0; 105.0; 105.0];

% SOC constraints 
cx = [0.5];    % coefficients for state cones (mu)
cu = [0.25];   % coefficients for input cones (mu)
Acx = [0];     % start indices for state cones 
Acu = [0];     % start indices for input cones 
qcx = [3];     % dimensions for state cones
qcu = [3];     % dimensions for input cones

% Setup solver
solver = TinyMPC();
solver.setup(A, B, Q, R, NHORIZON, 'rho', 1.0, 'fdyn', fdyn, ...
             'max_iter', 100, 'abs_pri_tol', 1e-5, 'abs_dua_tol', 1e-5);

solver.set_bound_constraints(x_min, x_max, u_min, u_max);

% Set cone constraints 
solver.set_cone_constraints(Acx, qcx, cx, Acu, qcu, cu);

% A quadratic descent reaches the ground with zero speed. Pad the endpoint
% so the last prediction horizon can look past the end of the simulation.
steps = 200;
dt = A(1,4);
remaining = max(1 - (0:steps+NHORIZON-1) / steps, 0);
start = [4; 2; 22];
position = start * (remaining.^2);
velocity = -2 * start * remaining / (steps * dt);
x_ref = [position; velocity];
u_ref = (diff(velocity, 1, 2) - fdyn(4:6)) / B(4,1);

xinit = x_ref(:,1);
xinit(1:2) = xinit(1:2) + [0.4; 0.2];  % Start off the reference to exercise feedback.
xgoal = zeros(NSTATES, 1);
x_current = xinit;
trajectory = zeros(NSTATES, steps);
controls = zeros(NINPUTS, steps);
tol = 1e-5;

for k = 1:steps
    solver.set_x0(x_current);
    solver.set_x_ref(x_ref(:,k:k+NHORIZON-1));
    solver.set_u_ref(u_ref(:,k:k+NHORIZON-2));
    assert(solver.solve() == 0, 'Solver did not converge at step %d.', k);
    solution = solver.get_solution();
    u = solution.controls(:,1);
    x_current = A * x_current + B * u + fdyn;
    trajectory(:,k) = x_current;
    controls(:,k) = u;

    % Check the simulated state and applied control, including both cones.
    feasible = all(u >= u_min - tol & u <= u_max + tol) && ...
        all(x_current >= x_min - tol & x_current <= x_max + tol) && ...
        norm(u(1:2)) <= cu(1) * u(3) + tol && ...
        norm(x_current(1:2)) <= cx(1) * x_current(3) + tol && ...
        x_current(3) >= -tol;
    assert(feasible, 'Constraint violation at step %d.', k);
end

distance = norm(x_current(1:3));
speed = norm(x_current(4:6));
fprintf('Final distance %.6f m, speed %.6f m/s\n', distance, speed);
assert(distance <= 1e-3 && speed <= 1e-3, 'Simulation ended before reaching the goal.');

% Plotting
figure('Position', [100, 100, 1200, 900]);
sgtitle('Rocket Landing with Constraints', 'FontSize', 16);

% 2D trajectory (X-Y view)
subplot(2, 2, 1);
plot(trajectory(1, :), trajectory(2, :), 'b-', 'LineWidth', 2); hold on;
scatter(xinit(1), xinit(2), 100, 'red', 'filled');
scatter(xgoal(1), xgoal(2), 100, 'green', 'filled');
xlabel('X (m)'); ylabel('Y (m)');
legend('Trajectory', 'Start', 'Goal', 'Location', 'best');
title('2D Trajectory (X-Y)');
grid on;

% Position vs time
subplot(2, 2, 2);
time_steps = 1:size(trajectory, 2);
plot(time_steps, trajectory(1, :), 'r-', 'LineWidth', 1.5); hold on;
plot(time_steps, trajectory(2, :), 'g-', 'LineWidth', 1.5);
plot(time_steps, trajectory(3, :), 'b-', 'LineWidth', 1.5);
yline(0, 'k--', 'Alpha', 0.5);
xlabel('Time Step'); ylabel('Position (m)');
legend('X', 'Y', 'Z', 'Ground', 'Location', 'best');
title('Position vs Time');
grid on;

% Velocity vs time
subplot(2, 2, 3);
plot(time_steps, trajectory(4, :), 'r-', 'LineWidth', 1.5); hold on;
plot(time_steps, trajectory(5, :), 'g-', 'LineWidth', 1.5);
plot(time_steps, trajectory(6, :), 'b-', 'LineWidth', 1.5);
xlabel('Time Step'); ylabel('Velocity (m/s)');
legend('Vx', 'Vy', 'Vz', 'Location', 'best');
title('Velocity vs Time');
grid on;

% Thrust vs time
subplot(2, 2, 4);
plot(time_steps, controls(1, :), 'r-', 'LineWidth', 1.5); hold on;
plot(time_steps, controls(2, :), 'g-', 'LineWidth', 1.5);
plot(time_steps, controls(3, :), 'b-', 'LineWidth', 1.5);
xlabel('Time Step'); ylabel('Thrust (N)');
legend('Thrust X', 'Thrust Y', 'Thrust Z', 'Location', 'best');
title('Thrust vs Time');
grid on;
