#include <simwise/dynamics/dynamics.h>
#include <simwise/math/quaternion.h>
#include <simwise/math/linalg.h>
#include <simwise/satellite/state.h>
#include <simwise/satellite/parameters.h>

namespace simwise {

Quaternion attitude_dynamics(const State &s, const Params &p){
    Vec4 q_vec = s.attitude.to_vec();
    // Initialization of quaternion derivative
    Mat4 om_matrix;
    om_matrix << 0 , -s.omega[0], -s.omega[1], -s.omega[2],
                 s.omega[0], 0, s.omega[2], -s.omega[1],
                 s.omega[1], -s.omega[2], 0, s.omega[0],
                 s.omega[2], s.omega[1], -s.omega[0], 0;


    Vec4 q_dot_vec = 0.5 * om_matrix * q_vec;

    Quaternion q_dot = Quaternion(q_dot_vec);
    return q_dot;
}

Vec3 velocity_dynamics(const State &s, const Params &p) {
    Vec3 cross = s.omega.cross(p.inertia * s.omega);
    Vec3 solution = solve_cholesky(p.inertia, p.torque - cross);
    return solution;
}

} // namespace simwise
