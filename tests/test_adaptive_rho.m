% Test both cache updates with sensitivities computed by TinyMPC.
repo = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo, 'src'), fullfile(repo, 'build'));
for recache = [false true]
    solver = TinyMPC();
    solver.setup([1 0.1; 0 1], [0.005; 0.1], diag([10 1]), 0.2, 16, ...
        'adaptive_rho', true, 'adaptive_rho_recache', recache, ...
        'max_iter', 500, 'abs_pri_tol', 1e-6, 'abs_dua_tol', 1e-6);
    solver.set_bound_constraints(-Inf, Inf, -0.75, 0.75);
    solver.set_x0([0.2; -0.05]);
    solver.set_x_ref([0.4; 0]);
    solver.set_u_ref(0);
    assert(solver.solve() == 0, 'Adaptive solver did not converge.');
    result = solver.get_solution();
    assert(abs(result.controls(1) - 0.75) < 1e-5, 'Expected an active input bound.');

    out = fullfile(repo, 'build', 'adaptive');
    solver.codegen(out);
    data = fileread(fullfile(out, 'src', 'tiny_data.cpp'));
    assert(contains(data, 'settings.adaptive_rho = 1;'));
    assert(contains(data, sprintf('settings.adaptive_rho_recache = %d;', recache)));
    assert(contains(data, 'settings.adaptive_rho_min = (tinytype)0;'));
    assert(contains(data, 'settings.adaptive_rho_max = (tinytype)0;'));
end
fprintf('test_adaptive_rho.m: PASSED\n');
