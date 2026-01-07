/*
 * simwise/math/linalg.h
 * Author: Carson Lauer
 * December 24, 2025
 *
 * Defines vector and matrix types and functions on them
 */

#pragma once
#include <Eigen/Dense>

namespace simwise {
    using Vec3 = Eigen::Vector3d;
    using Vec4 = Eigen::Vector4d;

    using Mat3 = Eigen::Matrix3d;
    using Mat4 = Eigen::Matrix4d;
    using Mat3x4 = Eigen::Matrix<double, 3, 4>;


    Vec3 solve_cholesky(Mat3 A, Vec3 b);
}
