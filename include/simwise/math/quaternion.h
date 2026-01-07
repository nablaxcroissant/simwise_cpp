/*
 * simwise/math/quaternion.h
 * Author: Carson Lauer
 * December 25, 2025
 *
 * Defines quaternion class, methods, and helper functions
 */

#pragma once
#include <simwise/math/linalg.h>

namespace simwise{

class Quaternion {
public:
    Vec4 q;

    // Construct quaternion from doubles
    Quaternion(double w, double x, double y, double z);
    // Construct quaternion from vector
    Quaternion(Vec4 q);
    // Construct identity quaternion
    Quaternion();
    // Quaternion axis angle
    Quaternion(Vec3 axis, double angle);
    
    // Returns the vector component of the quaternion
    Vec4 to_vec() const;

    // Returns a copy of the conjugated quaternion
    Quaternion conjugate() const;
    // Returns a copy of the quaternion inverse
    Quaternion inverse() const;

    // Normalize quaternion in place
    void normalize();

    // Return a copy of the normalized quaternion
    Quaternion normalized() const;
    
    // Quaternion multiplication
    Quaternion mult(const Quaternion &q) const;

    Quaternion mult(const double &a) const;

    Quaternion apply(const Vec3 &w);

    // Quaternion multiplication overload
    Quaternion operator*(const Quaternion &q) const;
    Quaternion operator*(const double &a) const;
    void operator*=(const double &a);

    // Operator overload addition (UNSTABLE)
    Quaternion operator+(const Quaternion &q) const;
    void operator+=(const Quaternion &q);

}; // class Quaternion

Quaternion as_quat(const Vec3 &w);

using Quat = Quaternion;

} // namespace simwise
