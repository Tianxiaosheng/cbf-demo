// src/cbf_filter.cpp
#include "cbf/cbf_filter.h"
#include <iostream>

namespace cbf {

CBFFilter::CBFFilter(const SafetyParams& params)
    : params_(params), barrier_(params), solver_(params) {}

QPResult CBFFilter::filter(const State& x, const Control& u_nom,
                          const std::vector<Obstacle>& obstacles) {
    if(!isSafe(x, obstacles)) {
        QPResult emergency;
        emergency.u_opt = getEmergencyBraking(x);
        emergency.feasible = true;
        return emergency;
    }

    auto constraints = buildConstraints(x, obstacles);
    QPResult result = solver_.solve(u_nom, constraints);

    if(!result.feasible) {
        result.u_opt = getEmergencyBraking(x);
    }
    
    return result;
}

std::vector<CBFConstraint> CBFFilter::buildConstraints(
    const State& x,
    const std::vector<Obstacle>& obstacles) {

    std::vector<CBFConstraint> constraints;
    double alpha = params_.alpha;

    for(const auto& obs : obstacles) {
        double h = barrier_.computeSafetyCBF(x, obs);
        double Lf_h;
        Eigen::RowVector2d Lg_h;
        barrier_.computeLieDerivatives(x, obs, Lf_h, Lg_h);

        constraints.emplace_back(Lf_h, Lg_h, h, alpha);
    }

    return constraints;
}

bool CBFFilter::isSafe(const State& x, const std::vector<Obstacle>& obstacles) const {
    for(const auto& obs : obstacles) {
        const double gap = obs.x - x(0) - obs.radius;
        if(gap <= 0.0) {
            return false;
        }
    }
    return true;
}

Control CBFFilter::getEmergencyBraking(const State& /* x */) const {
    Control u_emergency;
    u_emergency(0) = -params_.a_max;  // 最大减速度
    u_emergency(1) = 0;                // 保持方向
    return u_emergency;
}

} // namespace cbf
