#include <iostream>

#include <simwise/satellite/satellite.h>
#include <simwise/satellite/parameters.h>
#include <simwise/satellite/state.h>

#include <simwise/dynamics/dynamics.h>

#include <simwise/math/linalg.h>
#include <simwise/math/constants.h>
#include <simwise/math/integrators.h>

using namespace simwise;

int main(int argc, char* argv[]){

    double dt = 0.5;
    State s;
    s.attitude = Quaternion();
    s.omega = Vec3{2.0 * constants::pi, 0, 0};
    s.t = 0.0;

    Params p;
    Mat3 inertia;
    inertia << 1, 0, 0,
               0, 1, 0,
               0, 0, 1;

    p.inertia = inertia;
    p.torque = {0, 0, 0};

    Satellite samwise = Satellite(s, p);
    samwise.propagate_lie(dt, 100);

    return 0;
}
