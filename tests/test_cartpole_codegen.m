% Test code generation for cartpole
clear; clc;
testRoot = fileparts(mfilename('fullpath'));
repoRoot = fileparts(testRoot);
addpath(fullfile(repoRoot, 'src'));
addpath(fullfile(repoRoot, 'build'));

A = [1.0, 0.01, 0.0, 0.0;
     0.0, 1.0, 0.039, 0.0;
     0.0, 0.0, 1.002, 0.01;
     0.0, 0.0, 0.458, 1.002];
B = [0.0; 0.02; 0.0; 0.067];
Q = diag([10.0, 1, 10, 1]);
R = diag([1.0]);
N = 20;
u_min = -0.5;
u_max = 0.5;

assert(exist('tinympc_matlab', 'file') == 3, 'Build the MEX extension before running this test.');
prob = TinyMPC();
prob.setup(A, B, Q, R, N, 'rho', 1.0);
prob.set_bound_constraints(-Inf, Inf, u_min, u_max);
outdir = 'out';
if ~exist(outdir, 'dir'), mkdir(outdir); end
prob.codegen(outdir);
assert(exist(fullfile(outdir, 'CMakeLists.txt'), 'file') == 2, 'Codegen failed: CMakeLists.txt missing');
fprintf('test_cartpole_codegen.m: PASSED\n');
