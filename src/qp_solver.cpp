// src/qp_solver.cpp
#include "cbf/qp_solver.h"
#include <iostream>
#include <algorithm>
#include <chrono>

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
    
    // 使用投影梯度法求解
    Control u_opt = projectGradientDescent(u_nom, constraints);
    
    auto end = std::chrono::high_resolution_clock::now();
    result.solve_time_ms = std::chrono::duration<double, std::milli>(end - start).count();
    
    // 检查可行性
    result.feasible = checkConstraints(u_opt, constraints);
    result.u_opt = u_opt;
    
    return result;
}

Control QPSolver::projectGradientDescent(const Control& u_nom,
                                        const std::vector<CBFConstraint>& constraints) {
    Control u = u_nom;
    double step_size = 0.1;
    int max_iter = 100;
    
    for(int iter = 0; iter < max_iter; ++iter) {
        // 计算梯度：目标函数 ||u - u_nom||^2 的梯度为 2*(u - u_nom)
        Control gradient = 2 * (u - u_nom);
        
        // 梯度下降
        Control u_new = u - step_size * gradient;
        
        // 投影到控制边界
        u_new(0) = std::max(u_min_(0), std::min(u_max_(0), u_new(0)));
        u_new(1) = std::max(u_min_(1), std::min(u_max_(1), u_new(1)));
        
        // 检查约束，如有违反则调整
        bool all_satisfied = true;
        for(const auto& cons : constraints) {
            double constraint_value = cons.Lf_h + cons.Lg_h * u_new + cons.alpha * cons.h;
            if(constraint_value < 0) {
                // 约束违反，向可行方向投影
                double violation = -constraint_value;
                Control correction = cons.Lg_h.transpose() * violation / (cons.Lg_h.squaredNorm() + 1e-6);
                u_new += correction;
                all_satisfied = false;
            }
        }
        
        // 再次投影到控制边界
        u_new(0) = std::max(u_min_(0), std::min(u_max_(0), u_new(0)));
        u_new(1) = std::max(u_min_(1), std::min(u_max_(1), u_new(1)));
        
        // 收敛检查
        if((u_new - u).norm() < 1e-4 && all_satisfied) {
            break;
        }
        
        u = u_new;
    }
    
    return u;
}

bool QPSolver::checkConstraints(const Control& u,
                               const std::vector<CBFConstraint>& constraints) {
    for(const auto& cons : constraints) {
        double value = cons.Lf_h + cons.Lg_h * u + cons.alpha * cons.h;
        if(value < -1e-4) {  // 允许微小数值误差
            return false;
        }
    }
    return true;
}

} // namespace cbf
