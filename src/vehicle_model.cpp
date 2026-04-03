// src/vehicle_model.cpp
#include "cbf/vehicle_model.h"
#include <cmath>
#include <algorithm>

namespace cbf {

VehicleModel::VehicleModel() : wheelbase_(2.7) {}

State VehicleModel::f(const State& x) const {
    State dx;
    double v = x(2);
    double theta = x(3);
    
    dx(0) = v * std::cos(theta);   // dx
    dx(1) = v * std::sin(theta);   // dy
    dx(2) = 0;                     // dv (漂移场中无加速度)
    dx(3) = 0;                     // dtheta
    
    return dx;
}

Eigen::Matrix<double, 4, 2> VehicleModel::g(const State& x) const {
    Eigen::Matrix<double, 4, 2> g;
    double v = x(2);
    
    g << 0, 0,
         0, 0,
         1, 0,
         0, v / wheelbase_;
    
    return g;
}

State VehicleModel::propagate(const State& x, const Control& u, double dt) const {
    State x_next;
    double v = x(2);
    double theta = x(3);
    double a = u(0);
    double delta = u(1);
    
    // 简化的自行车模型
    x_next(0) = x(0) + v * std::cos(theta) * dt;
    x_next(1) = x(1) + v * std::sin(theta) * dt;
    x_next(2) = x(2) + a * dt;
    x_next(3) = x(3) + (v * std::tan(delta) / wheelbase_) * dt;
    
    return x_next;
}

State VehicleModel::getConservativeState(const State& x) const {
    // 保守状态：当前车道内匀速行驶或停车
    State x_conservative = x;
    x_conservative(2) = std::max(0.0, x(2) * 0.5);  // 减速50%或停车
    return x_conservative;
}

} // namespace cbf
