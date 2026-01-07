/*
 * simwise/satellite/satellite.cpp
 * Author: Carson Lauer
 * Last Updated: January 2, 2026
 */
#include <fstream>
#include <iostream>

#include <simwise/satellite/satellite.h>
#include <simwise/dynamics/dynamics.h>
#include <simwise/math/linalg.h>
#include <simwise/math/integrators.h>

namespace simwise {

Satellite::Satellite(Params init_params) {
    this->sat_params = init_params;
}
Satellite::Satellite(State init_state, Params init_params){
    this->sat_state = init_state;
    this->sat_params = init_params;
}

State satellite_dynamics(double time, const State &s, const Params &p) {
    State normed = s;
    normed.attitude.normalize();
    State out;
    out.attitude = attitude_dynamics(normed, p);
    out.omega = velocity_dynamics(normed, p);
    out.t = 1;
    return out;
}

StateTangentDot satellite_tangent_dynamics(double time, const State &s, const Params &p) 
{
    StateTangentDot d;
    d.omega = s.omega;
    d.omega_dot = velocity_dynamics(s, p);
    d.time = 1;
    return d;
}

State satellite_tangent_apply(double time, const State &s, const StateTangentDot &d, const Params &p) 
{
    State out = s;
    double angle = d.omega.norm();
    Vec3 axis = d.omega / angle;
    Quaternion attitude_dot = Quaternion(axis, angle);
    out.attitude = attitude_dot * out.attitude;
    out.omega += d.omega_dot;
    out.t += d.time;
    return out;
}

void Satellite::propagate(double dt, int n_steps){
    std::ofstream out("result.csv");
    out << "t,q0,q1,q2,q3\n";
    for (int i = 0; i < n_steps; i++){ 
        std::cout << "Running propagate step " << i << std::endl;
        Vec4 q = this->sat_state.attitude.to_vec();
        double t = this->sat_state.t;
        out << t << ',' << q[0] << ',' << q[1] << ',' << q[2] << ',' << q[3] << "\n";

        State updated_state = rk4_step<State, Params>(dt, 
                this->sat_state.t, 
                this->sat_state, 
                satellite_dynamics, 
                this->sat_params);
        this->sat_state = updated_state;
    }
}


void Satellite::propagate_lie(double dt, int n_steps)
{
    std::ofstream out("result.csv");
    out << "t,q0,q1,q2,q3\n";

    for (int i = 0; i < n_steps; i++) 
    {
        std::cout << "Running propagate step " << i << std::endl;
        Vec4 q = this->sat_state.attitude.to_vec();
        double t = this->sat_state.t;
        out << t << ',' << q[0] << ',' << q[1] << ',' << q[2] << ',' << q[3] << "\n";


        State updated_state = rk4_step_quaternion<State, Params, StateTangentDot>(dt,
                this->sat_state.t,
                this->sat_state,
                satellite_tangent_dynamics,
                satellite_tangent_apply,
                this->sat_params);

        this->sat_state = updated_state;
    }

}

}
