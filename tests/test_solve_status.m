% Ensure the wrapper reports both non-convergence and success.
repo = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo, 'src'), fullfile(repo, 'build'));
assert(exist('tinympc_matlab', 'file') == 3, 'Build the MEX extension before running this test.');

for limit = [1, 500]
    solver = TinyMPC();
    solver.setup([1 0.1; 0 1], [0.005; 0.1], diag([10 1]), 0.2, 16, ...
        'max_iter', limit, 'abs_pri_tol', 1e-6, 'abs_dua_tol', 1e-6);
    solver.set_bound_constraints(-Inf, Inf, -0.75, 0.75);
    solver.set_x0([0.2; -0.05]);
    solver.set_x_ref([0.4; 0]);
    solver.set_u_ref(0);
    status = solver.solve();
    [iterations, nativeStatus, ~, ~] = tinympc_matlab('get_stats', false);
    if limit == 1
        assert(iterations == 1 && nativeStatus ~= 1, 'Expected to reach the iteration limit.');
        assert(status ~= 0, 'solve() reported success after reaching the iteration limit.');
    else
        assert(nativeStatus == 1 && status == 0, 'Expected a converged solve.');
    end
end
fprintf('test_solve_status.m: PASSED\n');
