/*
 * simwise/control/controller.h
 * Author: Carson Lauer
 * Last Modified: December 28, 2025
 */
#pragma once
#include <simwise/satellite/state.h>
#include <simwise/satellite/parameters.h>
#include <simwise/math/linalg.h>

namespace simwise{

class BaseController{
    BaseController();
    
    Vec3 calculate_control_torque(State &s, Params &p);

};

}
