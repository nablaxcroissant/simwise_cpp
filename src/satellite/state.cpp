/*
 * simwise/satellite/state.cpp
 * Author: Carson Lauer
 * Last Updated: January 7, 2025
 */

#include <simwise/satellite/state.h>

namespace simwise{

State State::operator+(const State &rhs) const {
    State out = *this;
    out.attitude += rhs.attitude;

    out.omega += rhs.omega;
    out.t += rhs.t;
    return out;
}

State State::operator*(double a) const {
    State out = *this;
    out.attitude *= a;
    out.omega *= a;
    out.t *= a;
    return out;
}

State operator*(double a, const State &s){
    return s * a;
}

StateTangentDot StateTangentDot::operator+(const StateTangentDot &rhs) const
{
    StateTangentDot out = *this;
    out.omega += rhs.omega;
    out.omega_dot += rhs.omega_dot;
    out.time += rhs.time;
    return out;
}

StateTangentDot StateTangentDot::operator*(double a) const
{
    StateTangentDot out = *this;
    out.omega *= a;
    out.omega_dot *= a;
    out.time *= a;
    return out;
}

StateTangentDot operator*(double a, const StateTangentDot &s)
{
    return s * a;
}

} // namespace simwise
