/* 
 * simwise/math/integrators.h
 * Author: Carson Lauer
 * Last updated: December 26, 2025
 */ 
#pragma once

namespace simwise{
    template <typename T, typename P>
    T rk4_step(double dt, double t, T x, T (*x_dot_function)(double, T, P), P parameters){
        T k1 = x_dot_function(t, x, parameters);
        T k2 = x_dot_function(t + 0.5 * dt, x + 0.5 * dt * k1, parameters);
        T k3 = x_dot_function(t + 0.5 * dt, x + 0.5 * dt * k2, parameters);
        T k4 = x_dot_function(t + dt, x + dt * k3, parameters);
        return x + (dt / 6.0) * ( k1 + 2.0 * k2 + 2.0 * k3 + k4);
    }

    template <typename T, typename P>
    T rk4_step(double dt, double t, const T &x, T (*x_dot_function)(double, const T&, const P&), const P &parameters){
        T k1 = x_dot_function(t, x, parameters);
        T k2 = x_dot_function(t + 0.5 * dt, x + 0.5 * dt * k1, parameters);
        T k3 = x_dot_function(t + 0.5 * dt, x + 0.5 * dt * k2, parameters);
        T k4 = x_dot_function(t + dt, x + dt * k3, parameters);
        return x + (dt / 6.0) * ( k1 + 2.0 * k2 + 2.0 * k3 + k4);
    }

    template <typename T, typename P, typename D>
    T rk4_step_quaternion(double dt, 
               double t, 
               const T &x, 
               D (*x_dot_function)(double, const T&, const P&), 
               T (*x_dot_apply)(double, const T&, const D&, const P&),
               const P &parameters)
    {
        D k1 = x_dot_function(t, x, parameters);
        T x_k1 = x_dot_apply(t + 0.5 * dt, x, k1, parameters);
        D k2 = x_dot_function(t + 0.5 * dt, x_k1, parameters);
        T x_k2 = x_dot_apply(t + 0.5 * dt, x, k2, parameters);
        D k3 = x_dot_function(t + 0.5 * dt, x_k2, parameters);
        T x_k3 = x_dot_apply(t + dt, x, k3, parameters);
        D k4 = x_dot_function(t + dt, x_k3, parameters);
        D k_final = (dt / 6.0) * ( k1 + 2.0 * k2 + 2.0 * k3 + k4);
        return x_dot_apply(t, x, k_final, parameters);
    }

}
