/* 
 * simwise/math/quaternion.cpp
 * Author: Carson Lauer
 * Last Updated: January 2, 2026
 */

#include <cmath>

#include <simwise/math/quaternion.h>
#include <simwise/math/linalg.h>

namespace simwise{

Quaternion::Quaternion(double w, double x, double y, double z) {
    this->q[0] = w;
    this->q[1] = x;
    this->q[2] = y;
    this->q[3] = z;
}

Quaternion::Quaternion(simwise::Vec4 q){
    this->q[0] = q[0];
    this->q[1] = q[1];
    this->q[2] = q[2];
    this->q[3] = q[3];
}

Quaternion::Quaternion() {
    this->q[0] = 1;
    this->q[1] = 0;
    this->q[2] = 0;
    this->q[3] = 0;
}

Quaternion::Quaternion(Vec3 axis, double angle) {
    axis.normalize();
    this->q[0] = std::cos(angle/2.0);
    double s = std::sin(angle/2.0);
    this->q[1] = s * axis[0];
    this->q[2] = s * axis[1];
    this->q[3] = s * axis[2];
}

// Returns the vector component of the quaternion
Vec4 Quaternion::to_vec() const{
    return this->q;
}

// Returns a copy of the conjugated quaternion
Quaternion Quaternion::conjugate() const{
    Quaternion conj = *this;
    conj.q[1] *= -1;
    conj.q[2] *= -1;
    conj.q[3] *= -1;
    return conj;
}
// Returns a copy of the quaternion inverse
Quaternion Quaternion::inverse() const{
    Quaternion inv = *this;
    double norm_sq = inv.q[0] * inv.q[0]
            + inv.q[1] * inv.q[1]
            + inv.q[2] * inv.q[2]
            + inv.q[3] * inv.q[3];
    inv.q[0] /= norm_sq;
    inv.q[1] /= - norm_sq;
    inv.q[2] /= - norm_sq;
    inv.q[3] /= - norm_sq;
    return inv;
}

// Normalize quaternion in place
void Quaternion::normalize(){
    double norm = std::sqrt(this->q[0] * this->q[0]
            + this->q[1] * this->q[1]
            + this->q[2] * this->q[2]
            + this->q[3] * this->q[3]);
    this->q[0] /= norm;
    this->q[1] /= norm;
    this->q[2] /= norm;
    this->q[3] /= norm;
}

// Return a copy of the normalized quaternion
Quaternion Quaternion::normalized() const {
    Quaternion normalized = *this;
    normalized.normalize();
    return normalized;
}

// Quaternion multiplication
Quaternion Quaternion::mult(const Quaternion& q) const{
    double s1 = this->q[0];
    double s2 = q.q[0];
    Vec3 v1{this->q[1], this->q[2], this->q[3]};
    Vec3 v2{q.q[1], q.q[2], q.q[3]};
    double snew = s1 * s2 - v1.dot(v2);
    Vec3 cross = v1.cross(v2);
    Vec3 vnew = s1 * v2 + s2 * v1 + cross;
    return Quaternion(snew, vnew[0], vnew[1], vnew[2]);
}

Quaternion Quaternion::mult(const double &a) const{
    Quaternion prod = *this;
    prod.q[0] *= a;
    prod.q[1] *= a;
    prod.q[2] *= a;
    prod.q[3] *= a;
    return prod;
}

Quaternion Quaternion::apply(const Vec3 &w) {
    return this->mult(as_quat(w).mult(this->conjugate()));
}

// Quaternion multiplication overload
Quaternion Quaternion::operator*(const Quaternion &q) const{
    return this->mult(q);
}
Quaternion Quaternion::operator*(const double &a) const{
    return this->mult(a);
}

void Quaternion::operator*=(const double &a){
    this->q[0] *= a;
    this->q[1] *= a;
    this->q[2] *= a;
    this->q[3] *= a;
}

// Operator overload addition (UNSTABLE)
Quaternion Quaternion::operator+(const Quaternion &q) const{
    Quaternion sum = *this;
    sum.q[0] += q.q[0];
    sum.q[1] += q.q[1];
    sum.q[2] += q.q[2];
    sum.q[3] += q.q[3];
    return sum;
}

void Quaternion::operator+=(const Quaternion &q){
    this->q[0] += q.q[0];
    this->q[1] += q.q[1];
    this->q[2] += q.q[2];
    this->q[3] += q.q[3];
}

Quaternion as_quat(const Vec3 &w) {
    return Quaternion(0, w[0], w[1], w[2]);
}

} // namespace simwise

