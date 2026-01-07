/*
 * simwise/satellite/parameters.h
 * Author: Carson Lauer
 * Last Updated: December 28, 2025
 */

#pragma once

#include <simwise/math/linalg.h>

namespace simwise{

struct Params {
    double mass;
    Mat3 inertia;
    Vec3 torque;
};

}
