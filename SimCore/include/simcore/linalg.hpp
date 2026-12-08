// Dense dynamic matrices for off-line work (trim, linearisation, modal analysis).
// Not used inside the real-time step.
#pragma once

#include <complex>
#include <vector>

namespace simcore {

class MatX {
public:
    MatX() = default;
    MatX(int rows, int cols, double fill = 0.0) : r_(rows), c_(cols), d_(static_cast<size_t>(rows * cols), fill) {}
    static MatX identity(int n);

    int rows() const { return r_; }
    int cols() const { return c_; }
    double& operator()(int i, int j) { return d_[static_cast<size_t>(i * c_ + j)]; }
    double operator()(int i, int j) const { return d_[static_cast<size_t>(i * c_ + j)]; }

    MatX operator*(const MatX& o) const;
    MatX block(int i0, int j0, int rows, int cols) const;
    // Sub-matrix made of the listed rows/columns, in the given order.
    MatX select(const std::vector<int>& idx) const;

private:
    int r_ = 0, c_ = 0;
    std::vector<double> d_;
};

// Solves A x = b with partial pivoting. Returns false if A is singular to working precision.
bool solveLinear(MatX A, std::vector<double> b, std::vector<double>& x);

// All eigenvalues of a real square matrix: Hessenberg reduction then Francis double-shift QR.
// Throws std::runtime_error if the QR iteration does not converge.
std::vector<std::complex<double>> eigenvalues(const MatX& A);

}  // namespace simcore
