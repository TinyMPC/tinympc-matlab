% Generate a standalone project and the reference trajectory for CTest.
repo = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo, 'src'), fullfile(repo, 'build'));
assert(exist('tinympc_matlab', 'file') == 3, 'Build the MEX extension before running this test.');

solver = TinyMPC();
N = 16;
solver.setup([1 0.1; 0 1], [0.005; 0.1], diag([10 1]), 0.2, N, ...
    'max_iter', 500, 'abs_pri_tol', 1e-6, 'abs_dua_tol', 1e-6);
solver.set_bound_constraints(-Inf, Inf, -0.75, 0.75);
out = fullfile(repo, 'build', 'generated project');
solver.codegen(out);

% Check that regeneration refreshes stale files and preserves user files.
marker = fullfile(out, 'tinympc', 'keep.txt');
writelines("keep", marker);
writelines("#error stale runtime", fullfile(out, 'tinympc', 'types.hpp'));
solver.codegen(out);
assert(isfile(marker), 'Regeneration removed a user file.');
assert(isfile(fullfile(out, 'tinympc', 'tiny_data.hpp')), 'Generated header missing.');

solver.set_x0([0.2; -0.05]);
solver.set_x_ref([0.4; 0]);
solver.set_u_ref(0);
solver.solve();
[~, solveStatus, ~, ~] = tinympc_matlab('get_stats', false);
assert(solveStatus == 1, 'Host solve failed to converge.');
result = solver.get_solution();
assert(abs(result.controls(1) - 0.75) < 1e-5, 'Expected the input bound to be active.');
file = fopen(fullfile(out, 'expected.txt'), 'w');
assert(file ~= -1, 'Unable to write the expected trajectory.');
fprintf(file, '%.17g\n', [result.states(:); result.controls(:)]);
assert(fclose(file) == 0, 'Unable to save the expected trajectory.');
