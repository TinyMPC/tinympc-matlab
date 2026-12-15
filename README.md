# TinyMPC MATLAB Interface

Use [TinyMPC](https://tinympc.org/) to solve model predictive control problems in MATLAB and generate standalone C++ solvers.

## Install from source

Use MATLAB R2024b or newer, a C++17 compiler and CMake 3.20 or newer on macOS or Linux. Use a compiler and CMake installation that target the same architecture as MATLAB. Run `matlabroot` in MATLAB. Before running the commands below, set `MATLAB_ROOT` in your shell to the directory it prints, for example `export MATLAB_ROOT="/Applications/MATLAB_R2026a.app"`.

On Ubuntu 24.04 with MATLAB R2025b, install GCC 12 and run `export CC=gcc-12 CXX=g++-12` before the first CMake configuration. This avoids a `GLIBCXX_3.4.32` load error with the default compiler. If you already configured CMake with another compiler, start with a fresh build directory. For other releases, check [MathWorks’ supported compilers](https://www.mathworks.com/support/requirements/previous-releases.html).

```bash
git clone --recurse-submodules https://github.com/TinyMPC/tinympc-matlab.git
cd tinympc-matlab
cmake -S . -B build -DMatlab_ROOT_DIR="$MATLAB_ROOT" -DCMAKE_BUILD_TYPE=Release
cmake --build build --target tinympc_matlab --parallel 2
```

If you already cloned the repository, run `git submodule update --init --recursive` from the repository root before building. Rebuild the MEX file after changing the C++ sources or switching the pinned revision.

## Run the examples

Set the MATLAB current folder to `tinympc-matlab`. Run these commands separately. Several examples clear variables and close figures.

```matlab
run('examples/cartpole_example_one_solve.m')
run('examples/cartpole_example_mpc.m')
run('examples/cartpole_example_mpc_reference_constrained.m')
run('examples/cartpole_example_code_generation.m')
run('examples/quadrotor_hover_code_generation.m')
run('examples/rocket_landing_constraints.m')
run('examples/interactive_cartpole.m')
```

The interactive example saves `examples/cartpole_animation.avi`. The generators and the interactive example write to `examples/out`. Build or copy a generated project before running another generator.

## Solve a problem

Keep the repository root as the MATLAB current folder. Run the MATLAB snippets in order in the same session. The first example solves a cartpole problem.

```matlab
% Add required paths
addpath('src'); addpath('build');

% System matrices (cartpole example)
A = [1.0  0.01  0.0   0.0;
     0.0  1.0   0.039 0.0;
     0.0  0.0   1.002 0.01;
     0.0  0.0   0.458 1.002];
B = [0.0; 0.02; 0.0; 0.067];
Q = diag([10.0, 1.0, 10.0, 1.0]);
R = 1.0;
N = 20;  % Horizon length

% Create and setup solver
solver = TinyMPC();
solver.setup(A, B, Q, R, N, 'rho', 1.0, 'verbose', false);

% Set initial state and references
x0 = [0.5; 0; 0; 0];  % Initial state
solver.set_x0(x0);
solver.set_x_ref(zeros(4, N));      % State reference trajectory
solver.set_u_ref(zeros(1, N-1));    % Control reference trajectory

% Solve and get solution
status = solver.solve();
if status ~= 0
    error('TinyMPC failed to converge (status %d).', status);
end
solution = solver.get_solution();  % Get actual solution

% Access solution
fprintf('First control: %.3f\n', solution.controls(1));
states_trajectory = solution.states;     % All predicted states (4×20)
controls_trajectory = solution.controls; % All predicted controls (1×19)
```

### Code generation

```matlab
% Setup solver
solver = TinyMPC();
u_min = -0.5; u_max = 0.5;  % Control bounds
solver.setup(A, B, Q, R, N, 'rho', 1.0);

% Set bounds explicitly
solver.set_bound_constraints([], [], u_min, u_max);

% Generate C++ code
solver.codegen('out/quickstart');
```

Run the shell commands below from the repository root. The generated folder contains the same solver sources and Eigen headers used by the wrapper. Keep the folder together when moving it. Build and run the standalone example with CMake 3.15+ and a C++17 compiler.

```bash
cmake -S out/quickstart -B out/quickstart/build -DCMAKE_BUILD_TYPE=Release
cmake --build out/quickstart/build
./out/quickstart/build/tiny_codegen_example
```

The example starts with zero initial state and references. Set these inputs again in your application before solving. When upgrading from an earlier version, generate into a fresh folder and compare the control trajectory before deployment. The corrected rho weighting can change the result.

### Adaptive rho

TinyMPC uses fixed rho by default. To enable adaptive rho, pass the option below during setup. The solver computes sensitivities on the first adaptive solve, including in generated code.

```matlab
solver = TinyMPC();
solver.setup(A, B, Q, R, N, 'rho', 1.0, 'adaptive_rho', true);
solver.codegen('out/adaptive');
```

By default, rho stays between 0.7 and 1.2 times the base rho. For example, a base of 85 gives a range of 59.5 to 102. Set positive `adaptive_rho_min` and `adaptive_rho_max` values to use absolute limits.

The default Taylor update approximates the cache. It can change the controls even when the solver reports convergence. To check the approximation on your problem, add `'adaptive_rho_recache', true` to the setup call and compare the trajectory with exact cache recomputation. Check that `solver.solve()` returns zero before using the trajectory.

If you already have sensitivity matrices, use `codegen_with_sensitivity` as shown in `examples/quadrotor_hover_code_generation.m`.

## API reference

`solver.get_solution()` returns a struct with `states` of size `nx × N` and `controls` of size `nu × (N-1)`.

| Method | Purpose |
| --- | --- |
| `set_bound_constraints` | Set lower and upper state bounds, then lower and upper input bounds. Use `[]` for an unspecified bound. |
| `set_linear_constraints`, `set_equality_constraints` | Set linear inequalities or paired inequalities for equalities. |
| `set_cone_constraints` | Set state cones first, then input cones. See the landing example. |
| `update_settings` | Pass name-value pairs to change solver settings. |
| `compute_sensitivity_autograd` | Compute the four sensitivity matrices by finite differences. |
| `codegen_with_sensitivity` | Generate code using precomputed sensitivities. |
| `reset` | Clear the solver state. |

## Run tests

From the repository root in MATLAB, run the following commands.

```matlab
run('tests/test_cache.m')
run('tests/test_settings.m')
run('tests/test_solve_status.m')
run('tests/test_adaptive_rho.m')
run('tests/test_cartpole_codegen.m')
run('tests/test_quadrotor_codegen.m')
run('tests/test_codegen_roundtrip.m')
```

Then compare the generated C++ solver with MATLAB from the repository root in a terminal.

```bash
cmake -S tests -B build/check -DGENERATED_DIR="$PWD/build/generated project" -DCMAKE_BUILD_TYPE=Release
cmake --build build/check --parallel 2
ctest --test-dir build/check --output-on-failure
```
