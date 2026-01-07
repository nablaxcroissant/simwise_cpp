/* 
 * simwise/dynamics/dynamics.h
 * Author: Carson Lauer
 * Last Updated: December 28, 2025
 */
#pragma once
#include <simwise/math/quaternion.h>
#include <simwise/math/linalg.h>
#include <simwise/satellite/state.h>
#include <simwise/satellite/parameters.h>

namespace simwise{

Quaternion attitude_dynamics(const State &s, const Params &p);

Vec3 velocity_dynamics(const State &s, const Params &p);

}
