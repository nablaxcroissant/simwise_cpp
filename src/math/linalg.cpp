/*
 * simwise/math/linalg.cpp
 * Author: Carson Lauer
 * Last Updated: January 2, 2026
 */
#include <simwise/math/linalg.h>
#include <Eigen/Dense>

namespace simwise {
    Vec3 solve_cholesky(Mat3 A, Vec3 b) {
        return A.llt().solve(b);
    }
} // namespace simwise
