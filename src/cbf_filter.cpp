// src/cbf_filter.cpp
#include "cbf/cbf_filter.h"
#include <iostream>

namespace cbf {

CBFFilter::CBFFilter(const SafetyParams& params)
    : params_(params), barrier_(params), solver_(params), 
      current_phase_(GamePhase::OBSERVATION) {}

QPResult CBFFilter::filter(const State& x, const Control& u_nom,
                          const std::vector<Obstacle>& obstacles,
                          GamePhase phase) {
    current_phase_ = phase;

    // 1. 检查当前状态是否安全
    if(!isSafe(x, obstacles)) {
        std::cout << "[CBF] Warning: Current state is unsafe!" << std::endl;
        QPResult emergency;
        emergency.u_opt = getEmergencyBraking(x);
        emergency.feasible = true;
        return emergency;
    }

    // 2. 构建CBF约束
    auto constraints = buildConstraints(x, obstacles, phase);

    // 3. 求解QP
    QPResult result = solver_.solve(u_nom, constraints);

    // 4. 如果不可行，触发保守策略
    if(!result.feasible) {
        std::cout << "[CBF] QP infeasible, switching to conservative mode" << std::endl;
        result.u_opt = getEmergencyBraking(x);
        result.feasible = true;
    }

    return result;
}

std::vector<CBFConstraint> CBFFilter::buildConstraints(
    const State& x,
    const std::vector<Obstacle>& obstacles,
    GamePhase phase) {

    std::vector<CBFConstraint> constraints;
    double alpha = barrier_.getAlphaByPhase(phase);

    // 1. 标准安全CBF约束（每个障碍物）
    for(const auto& obs : obstacles) {
        double h = barrier_.computeSafetyCBF(x, obs);
        double Lf_h;
        Eigen::RowVector2d Lg_h;
        barrier_.computeLieDerivatives(x, obs, Lf_h, Lg_h);

        constraints.emplace_back(Lf_h, Lg_h, h, alpha, CBFType::SAFETY);
    }

    // 2. 可逆性CBF约束（仅在试探阶段）
    if(phase == GamePhase::PROBING) {
        State x_cons = model_.getConservativeState(x);
        double h_rev = barrier_.computeReversibilityCBF(x, x_cons);
        double Lf_h_rev;
        Eigen::RowVector2d Lg_h_rev;
        barrier_.computeReversibilityLieDerivatives(x, x_cons, Lf_h_rev, Lg_h_rev);

        constraints.emplace_back(Lf_h_rev, Lg_h_rev, h_rev, alpha, CBFType::REVERSIBILITY);
    }

    return constraints;
}

bool CBFFilter::isSafe(const State& x, const std::vector<Obstacle>& obstacles) const {
    for(const auto& obs : obstacles) {
        double h = barrier_.computeSafetyCBF(x, obs);
        if(h < 0) {
            return false;  // 已进入危险区域
        }
    }
    return true;
}

Control CBFFilter::getEmergencyBraking(const State& x) const {
    Control u_emergency;
    u_emergency(0) = -params_.a_max;  // 最大减速度
    u_emergency(1) = 0;                // 保持方向
    return u_emergency;
}

} // namespace cbf
