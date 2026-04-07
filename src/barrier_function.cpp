// src/barrier_function.h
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

double BarrierFunction::computeReversibilityCBF(const State& x, const Obstacle& obs) const {
    double dx = x(0) - obs.x;
    double dy = x(1) - obs.y;
    double distance = std::sqrt(dx*dx + dy*dy) - obs.radius;
    double v = x(2);
    
    // h_rev = (distance - d_min) - 制动距离
    return distance - params_.d_min - (v * v) / (2.0 * params_.a_max);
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

void BarrierFunction::computeReversibilityLieDerivatives(const State& x, const Obstacle& obs,
                                                        double& Lf_h, Eigen::RowVector2d& Lg_h) const {
    double dx = x(0) - obs.x;
    double dy = x(1) - obs.y;
    double distance = std::sqrt(dx*dx + dy*dy);
    
    if(distance < 1e-6) {
        Lf_h = 0;
        Lg_h << 0, 0;
        return;
    }

    // ∇h_rev = [dx/d, dy/d, -v/a_max, 0]
    Eigen::RowVector4d grad_h;
    grad_h << dx/distance, dy/distance, -x(2) / params_.a_max, 0;
    
    VehicleModel model;
    Lf_h = grad_h * model.f(x) - (dx * obs.vx + dy * obs.vy) / distance;  // 减去障碍物速度贡献
    Lg_h = grad_h * model.g(x);
}

double BarrierFunction::getAlphaByPhase(GamePhase phase) const {
    switch(phase) {
        case GamePhase::OBSERVATION: return 3.0;   // 增加使约束更强
        case GamePhase::PROBING: return 3.5;       
        case GamePhase::RESPONSE: return 4.0;      // 主要使用模式，更强约束
        case GamePhase::EXECUTION: return 5.0;     // 紧急时加强收缩速度
        default: return 3.0;
    }
}

} // namespace cbf
