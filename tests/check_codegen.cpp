#include <tinympc/tiny_api.hpp>
#include <tinympc/tiny_data.hpp>
#include <cmath>
#include <fstream>
#include <iostream>

// Compare every state and input in column-major order against the host solve.
static bool matches(std::istream &expected, const tinyMatrix &actual)
{
    for (Eigen::Index i = 0; i < actual.size(); ++i) {
        double value;
        if (!(expected >> value) || !std::isfinite(actual.data()[i]) ||
            std::abs(value - actual.data()[i]) > 1e-8) {
            std::cerr << "Trajectory mismatch at index " << i << '\n';
            return false;
        }
    }
    return true;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 1;
    std::ifstream expected(argv[1]);
    const int n = tiny_solver.work->N;
    tinyVector x0(2);
    x0 << 0.2, -0.05;
    tinyMatrix xr = tinyMatrix::Zero(2, n);
    xr.row(0).setConstant(0.4);
    if (tiny_set_x0(&tiny_solver, x0) || tiny_set_x_ref(&tiny_solver, xr) ||
        tiny_set_u_ref(&tiny_solver, tinyMatrix::Zero(1, n - 1)) ||
        tiny_solve(&tiny_solver)) return 1;

    return matches(expected, tiny_solver.solution->x) &&
           matches(expected, tiny_solver.solution->u) &&
           (expected >> std::ws).eof() ? 0 : 1;
}
