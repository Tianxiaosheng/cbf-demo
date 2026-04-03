// src/barrier_function.cpp
#include "cbf/barrier_function.h"
#include "cbf/vehicle_model.h"
#include <cmath>

namespace cbf {

BarrierFunction::BarrierFunction(const SafetyParams& params) 
    : params_(params), d_min_rev_(5.0) {}

double BarrierFunction::computeSafetyCBF(const State& x, const Obstacle& obs) const {
    double dx = x(0) - obs.x;
    double dy = x(1) - obs.y;
    double distance = std::sqrt(dx*dx + dy*dy);
    
    // 椭圆型安全区域（考虑障碍物半径）
    return distance - obs.radius - params_.d_min;
}

double BarrierFunction::computeReversibilityCBF(const State& x, const State& x_cons) const {
    double dx = x(0) - x_cons(0);
    double dy = x(1) - x_cons(1);
    double distance = std::sqrt(dx*dx + dy*dy);
    
    return distance - d_min_rev_;
}

void BarrierFunction::computeLieDerivatives(const State& x, const Obstacle& obs,
                                           double& Lf_h, Eigen::RowVector2d& Lg_h) const {
    double dx = x(0) - obs.x;
    double dy = x(1) - obs.y;
    double distance = std::sqrt(dx*dx + dy*dy);

    // 梯度 dh/dx
    Eigen::RowVector4d grad_h;
    grad_h << dx/distance, dy/distance, 0, 0;

    // 车辆模型
    VehicleModel model;

    // Lf_h = grad_h * f(x)
    Lf_h = grad_h * model.f(x);

    // Lg_h = grad_h * g(x)
    Lg_h = grad_h * model.g(x);
}

void BarrierFunction::computeReversibilityLieDerivatives(const State& x, const State& x_cons,
                                                        double& Lf_h, Eigen::RowVector2d& Lg_h) const {
    double dx = x(0) - x_cons(0);
    double dy = x(1) - x_cons(1);
    double distance = std::sqrt(dx*dx + dy*dy);
    
    Eigen::RowVector4d grad_h;
    grad_h << dx/distance, dy/distance, 0, 0;
    
    VehicleModel model;
    Lf_h = grad_h * model.f(x);
    Lg_h = grad_h * model.g(x);
}

double BarrierFunction::getAlphaByPhase(GamePhase phase) const {
    switch(phase) {
        case GamePhase::OBSERVATION: return 0.5;
        case GamePhase::PROBING: return 1.0;
        case GamePhase::RESPONSE: return 2.0;
        case GamePhase::EXECUTION: return 5.0;
        default: return 1.0;
    }
}

} // namespace cbf
