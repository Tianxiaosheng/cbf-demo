// src/qp_solver.cpp
#include "cbf/qp_solver.h"
#include <iostream>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace cbf {

QPSolver::QPSolver(const SafetyParams& params) 
    : params_(params) {
    u_min_ << -params.a_max, -params.delta_max;
    u_max_ << params.a_max, params.delta_max;
}

void QPSolver::setControlBounds(const Control& u_min, const Control& u_max) {
    u_min_ = u_min;
    u_max_ = u_max;
}

QPResult QPSolver::solve(const Control& u_nom,
                        const std::vector<CBFConstraint>& constraints) {
    QPResult result;
    auto start = std::chrono::high_resolution_clock::now();
    
    Control u_opt = projectToSafeControl(u_nom, constraints);
    
    auto end = std::chrono::high_resolution_clock::now();
    result.solve_time_ms = std::chrono::duration<double, std::milli>(end - start).count();
    
    // 检查可行性
    result.feasible = checkConstraints(u_opt, constraints);
    result.u_opt = u_opt;
    
    return result;
}

Control QPSolver::projectToSafeControl(const Control& u_nom,
                                      const std::vector<CBFConstraint>& constraints) {
    Control u = u_nom;
    u(0) = std::max(u_min_(0), std::min(u_max_(0), u(0)));
    u(1) = std::max(u_min_(1), std::min(u_max_(1), u(1)));

    double accel_lower = u_min_(0);
    double accel_upper = u_max_(0);

    for(const auto& cons : constraints) {
        const double accel_coeff = cons.Lg_h(0);
        const double rhs = -cons.Lf_h - cons.alpha * cons.h - cons.Lg_h(1) * u(1);

        if(std::abs(accel_coeff) < 1e-9) {
            continue;
        }

        const double bound = rhs / accel_coeff;
        if(accel_coeff > 0.0) {
            accel_lower = std::max(accel_lower, bound);
        } else {
            accel_upper = std::min(accel_upper, bound);
        }
    }

    if(accel_lower > accel_upper) {
        u(0) = u_min_(0);
        return u;
    }

    u(0) = std::max(accel_lower, std::min(accel_upper, u(0)));
    return u;
}

bool QPSolver::checkConstraints(const Control& u,
                               const std::vector<CBFConstraint>& constraints) {
    for(const auto& cons : constraints) {
        double value = cons.Lf_h + cons.Lg_h * u + cons.alpha * cons.h;
        if(value < -1e-6) {
            return false;
        }
    }
    return true;
}

} // namespace cbf
