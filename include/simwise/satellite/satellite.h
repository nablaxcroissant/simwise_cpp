/*
 * simwise/satellite/satellite.h
 * Author: Carson Lauer
 * Last Updated: December 28, 2025
 */
#pragma once

#include <simwise/satellite/parameters.h>
#include <simwise/satellite/state.h>

namespace simwise {

class Satellite{
public:
    Satellite(Params init_params);
    Satellite(State init_state, Params init_params);

    // Returns derivatives of state


    void propagate(double dt, int n_steps);
    void propagate_lie(double dt, int n_steps);

private:
    State sat_state;
    Params sat_params;
}; // class satellite

State satellite_dynamics(double time, const State &s, const Params &p);
StateTangentDot satellite_tangent_dynamics(double time, const State &s, const Params &p);
State satellite_tangent_apply(double time, const State &s, const StateTangentDot &d, const Params &p);

} // namespace simwise
