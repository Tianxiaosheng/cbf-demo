// src/barrier_function.h
#include "cbf/barrier_function.h"
#include "cbf/vehicle_model.h"
#include <cmath>

namespace cbf {

BarrierFunction::BarrierFunction(const SafetyParams& params) 
    : params_(params) {}

double BarrierFunction::computeSafetyCBF(const State& x, const Obstacle& obs) const {
    const double ego_speed_x = x(2) * std::cos(x(3));
    const double relative_speed = std::max(0.0, ego_speed_x - obs.vx);
    const double gap = obs.x - x(0) - obs.radius;

    return gap - params_.d_min - params_.time_headway * relative_speed;
}

void BarrierFunction::computeLieDerivatives(const State& x, const Obstacle& obs,
                                           double& Lf_h, Eigen::RowVector2d& Lg_h) const {
    const double theta = x(3);
    const double v = x(2);
    const double ego_speed_x = v * std::cos(theta);
    const bool closing = ego_speed_x > obs.vx;

    VehicleModel model;

    Eigen::RowVector4d grad_h;
    grad_h << -1.0, 0.0, 0.0, 0.0;

    if(closing) {
        grad_h(2) = -params_.time_headway * std::cos(theta);
        grad_h(3) = params_.time_headway * v * std::sin(theta);
    }

    Lf_h = obs.vx + grad_h * model.f(x);
    Lg_h = grad_h * model.g(x);
}

} // namespace cbf
