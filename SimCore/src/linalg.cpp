#include "simcore/linalg.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace simcore {

MatX MatX::identity(int n) {
    MatX m(n, n);
    for (int i = 0; i < n; ++i) m(i, i) = 1.0;
    return m;
}

MatX MatX::operator*(const MatX& o) const {
    if (c_ != o.r_) throw std::invalid_argument("MatX: dimension mismatch");
    MatX r(r_, o.c_);
    for (int i = 0; i < r_; ++i)
        for (int k = 0; k < c_; ++k) {
            const double a = (*this)(i, k);
            if (a == 0.0) continue;
            for (int j = 0; j < o.c_; ++j) r(i, j) += a * o(k, j);
        }
    return r;
}

MatX MatX::block(int i0, int j0, int rows, int cols) const {
    MatX r(rows, cols);
    for (int i = 0; i < rows; ++i)
        for (int j = 0; j < cols; ++j) r(i, j) = (*this)(i0 + i, j0 + j);
    return r;
}

MatX MatX::select(const std::vector<int>& idx) const {
    const int n = static_cast<int>(idx.size());
    MatX r(n, n);
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) r(i, j) = (*this)(idx[static_cast<size_t>(i)], idx[static_cast<size_t>(j)]);
    return r;
}

bool solveLinear(MatX A, std::vector<double> b, std::vector<double>& x) {
    const int n = A.rows();
    for (int k = 0; k < n; ++k) {
        int piv = k;
        for (int i = k + 1; i < n; ++i)
            if (std::abs(A(i, k)) > std::abs(A(piv, k))) piv = i;
        if (std::abs(A(piv, k)) < 1e-300) return false;
        if (piv != k) {
            for (int j = 0; j < n; ++j) std::swap(A(k, j), A(piv, j));
            std::swap(b[static_cast<size_t>(k)], b[static_cast<size_t>(piv)]);
        }
        for (int i = k + 1; i < n; ++i) {
            const double f = A(i, k) / A(k, k);
            if (f == 0.0) continue;
            for (int j = k; j < n; ++j) A(i, j) -= f * A(k, j);
            b[static_cast<size_t>(i)] -= f * b[static_cast<size_t>(k)];
        }
    }
    x.assign(static_cast<size_t>(n), 0.0);
    for (int i = n - 1; i >= 0; --i) {
        double s = b[static_cast<size_t>(i)];
        for (int j = i + 1; j < n; ++j) s -= A(i, j) * x[static_cast<size_t>(j)];
        x[static_cast<size_t>(i)] = s / A(i, i);
    }
    return true;
}

namespace {

double sign(double a, double b) { return b >= 0.0 ? std::abs(a) : -std::abs(a); }

// 1-based work array so that the classical Hessenberg/QR algorithms can be transcribed faithfully
// (Press et al., Numerical Recipes, routines elmhes and hqr).
struct Work {
    int n;
    std::vector<double> d;
    explicit Work(int n_) : n(n_), d(static_cast<size_t>((n_ + 1) * (n_ + 1)), 0.0) {}
    double& operator()(int i, int j) { return d[static_cast<size_t>(i * (n + 1) + j)]; }
};

void elmhes(Work& a, int n) {
    for (int m = 2; m < n; ++m) {
        double x = 0.0;
        int i = m;
        for (int j = m; j <= n; ++j)
            if (std::abs(a(j, m - 1)) > std::abs(x)) { x = a(j, m - 1); i = j; }
        if (i != m) {
            for (int j = m - 1; j <= n; ++j) std::swap(a(i, j), a(m, j));
            for (int j = 1; j <= n; ++j) std::swap(a(j, i), a(j, m));
        }
        if (x != 0.0) {
            for (i = m + 1; i <= n; ++i) {
                double y = a(i, m - 1);
                if (y != 0.0) {
                    y /= x;
                    a(i, m - 1) = y;
                    for (int j = m; j <= n; ++j) a(i, j) -= y * a(m, j);
                    for (int j = 1; j <= n; ++j) a(j, m) += y * a(j, i);
                }
            }
        }
    }
}

void hqr(Work& a, int n, std::vector<double>& wr, std::vector<double>& wi) {
    int nn, m, l, k, j, its, i, mmin;
    double z = 0, y = 0, x = 0, w = 0, v = 0, u = 0, t = 0, s = 0, r = 0, q = 0, p = 0, anorm = 0;
    for (i = 1; i <= n; ++i)
        for (j = std::max(i - 1, 1); j <= n; ++j) anorm += std::abs(a(i, j));
    nn = n;
    t = 0.0;
    while (nn >= 1) {
        its = 0;
        do {
            for (l = nn; l >= 2; --l) {
                s = std::abs(a(l - 1, l - 1)) + std::abs(a(l, l));
                if (s == 0.0) s = anorm;
                if (std::abs(a(l, l - 1)) + s == s) { a(l, l - 1) = 0.0; break; }
            }
            x = a(nn, nn);
            if (l == nn) {
                wr[static_cast<size_t>(nn)] = x + t;
                wi[static_cast<size_t>(nn--)] = 0.0;
            } else {
                y = a(nn - 1, nn - 1);
                w = a(nn, nn - 1) * a(nn - 1, nn);
                if (l == nn - 1) {
                    p = 0.5 * (y - x);
                    q = p * p + w;
                    z = std::sqrt(std::abs(q));
                    x += t;
                    if (q >= 0.0) {
                        z = p + sign(z, p);
                        wr[static_cast<size_t>(nn - 1)] = wr[static_cast<size_t>(nn)] = x + z;
                        if (z != 0.0) wr[static_cast<size_t>(nn)] = x - w / z;
                        wi[static_cast<size_t>(nn - 1)] = wi[static_cast<size_t>(nn)] = 0.0;
                    } else {
                        wr[static_cast<size_t>(nn - 1)] = wr[static_cast<size_t>(nn)] = x + p;
                        wi[static_cast<size_t>(nn - 1)] = -(wi[static_cast<size_t>(nn)] = z);
                    }
                    nn -= 2;
                } else {
                    if (its == 60) throw std::runtime_error("eigenvalues: QR iteration did not converge");
                    if (its == 10 || its == 20) {  // exceptional shift
                        t += x;
                        for (i = 1; i <= nn; ++i) a(i, i) -= x;
                        s = std::abs(a(nn, nn - 1)) + std::abs(a(nn - 1, nn - 2));
                        y = x = 0.75 * s;
                        w = -0.4375 * s * s;
                    }
                    ++its;
                    for (m = nn - 2; m >= l; --m) {
                        z = a(m, m);
                        r = x - z;
                        s = y - z;
                        p = (r * s - w) / a(m + 1, m) + a(m, m + 1);
                        q = a(m + 1, m + 1) - z - r - s;
                        r = a(m + 2, m + 1);
                        s = std::abs(p) + std::abs(q) + std::abs(r);
                        p /= s; q /= s; r /= s;
                        if (m == l) break;
                        u = std::abs(a(m, m - 1)) * (std::abs(q) + std::abs(r));
                        v = std::abs(p) * (std::abs(a(m - 1, m - 1)) + std::abs(z) + std::abs(a(m + 1, m + 1)));
                        if (u + v == v) break;
                    }
                    for (i = m + 2; i <= nn; ++i) {
                        a(i, i - 2) = 0.0;
                        if (i != m + 2) a(i, i - 3) = 0.0;
                    }
                    for (k = m; k <= nn - 1; ++k) {
                        if (k != m) {
                            p = a(k, k - 1);
                            q = a(k + 1, k - 1);
                            r = 0.0;
                            if (k != nn - 1) r = a(k + 2, k - 1);
                            if ((x = std::abs(p) + std::abs(q) + std::abs(r)) != 0.0) { p /= x; q /= x; r /= x; }
                        }
                        if ((s = sign(std::sqrt(p * p + q * q + r * r), p)) != 0.0) {
                            if (k == m) {
                                if (l != m) a(k, k - 1) = -a(k, k - 1);
                            } else {
                                a(k, k - 1) = -s * x;
                            }
                            p += s;
                            x = p / s; y = q / s; z = r / s;
                            q /= p; r /= p;
                            for (j = k; j <= nn; ++j) {
                                p = a(k, j) + q * a(k + 1, j);
                                if (k != nn - 1) { p += r * a(k + 2, j); a(k + 2, j) -= p * z; }
                                a(k + 1, j) -= p * y;
                                a(k, j) -= p * x;
                            }
                            mmin = nn < k + 3 ? nn : k + 3;
                            for (i = l; i <= mmin; ++i) {
                                p = x * a(i, k) + y * a(i, k + 1);
                                if (k != nn - 1) { p += z * a(i, k + 2); a(i, k + 2) -= p * r; }
                                a(i, k + 1) -= p * q;
                                a(i, k) -= p;
                            }
                        }
                    }
                }
            }
        } while (l < nn - 1);
    }
}

}  // namespace

std::vector<std::complex<double>> eigenvalues(const MatX& A) {
    const int n = A.rows();
    if (n != A.cols()) throw std::invalid_argument("eigenvalues: matrix must be square");
    if (n == 0) return {};
    Work a(n);
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) a(i + 1, j + 1) = A(i, j);
    elmhes(a, n);
    std::vector<double> wr(static_cast<size_t>(n + 1)), wi(static_cast<size_t>(n + 1));
    hqr(a, n, wr, wi);
    std::vector<std::complex<double>> ev;
    ev.reserve(static_cast<size_t>(n));
    for (int i = 1; i <= n; ++i) ev.emplace_back(wr[static_cast<size_t>(i)], wi[static_cast<size_t>(i)]);
    std::sort(ev.begin(), ev.end(), [](auto a1, auto b1) {
        return a1.real() != b1.real() ? a1.real() < b1.real() : a1.imag() < b1.imag();
    });
    return ev;
}

}  // namespace simcore
