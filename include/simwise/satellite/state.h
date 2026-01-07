/* 
 * simwise/satellite/state.h
 * Author Carson Lauer
 * December 26, 2025
 */
#pragma once
#include <simwise/math/linalg.h>
#include <simwise/math/quaternion.h>

namespace simwise{

/*
 * Orbital Element struct
 */
struct OrbitalElements {
    double a;       // semi-major axis [m]
    double e;       // eccentricity
    double i;       // inclination [rad]
    double Omega;   // RAAN [rad]
    double om;      // argument of periapsis [rad]
    double nu;      // true anomaly [rad]
};

/* 
 * Satellite state struct
 */
struct State{
    Quaternion attitude;              // Attitude relative to eci
    Vec3 omega;                       // Angular velocity in body frame
    double t;                         // Time [seconds] TODO: MJD
    OrbitalElements orbital_elements; // Orbital elements
    Vec3 r_eci;                       // Position in eci
    Vec3 v_eci;                       // Velocity in eci
    
    State operator+(const State &rhs) const;
    
    State operator*(double a) const;

    friend State operator*(double a, const State &s);
};

/*
 * Satellite state derivative struct for Runge-Kutta Munthe-Kaas
 * Essentially it just includes omega, omega_dot, and dt/dt
 */
struct StateTangentDot {
    Vec3 omega;
    Vec3 omega_dot;
    double time;

    StateTangentDot operator+(const StateTangentDot &rhs) const;

    StateTangentDot operator*(double a) const;

    friend StateTangentDot operator*(double a, const StateTangentDot &d);
};

} // namespace simwise

