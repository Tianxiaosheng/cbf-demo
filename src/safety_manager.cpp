// src/safety_manager.cpp
#include "cbf/safety_manager.h"
#include <algorithm>
#include <iostream>
#include <cmath>
#include <limits>

namespace cbf {

SafetyManager::SafetyManager(const SafetyParams& params)
    : cbf_filter_(params), params_(params) {}

Control SafetyManager::computeSafeBackup(const State& x,
                                        const Control& u_nominal,
                                        const std::vector<Obstacle>& obstacles,
                                        GamePhase phase) {
    // 使用CBF滤波器生成安全控制
    QPResult result = cbf_filter_.filter(x, u_nominal, obstacles, phase);

    // 记录性能指标
    static int call_count = 0;
    if(++call_count % 100 == 0) {
        std::cout << "[SafetyManager] QP solve time: " 
                  << result.solve_time_ms << " ms" << std::endl;
    }
    
    return result.u_opt;
}

bool SafetyManager::canTransitionTo(const State& x,
                                   const std::vector<Obstacle>& obstacles,
                                   GamePhase from, GamePhase to) {
    return checkTransitionCondition(x, obstacles, from, to);
}

bool SafetyManager::checkTransitionCondition(const State& x,
                                            const std::vector<Obstacle>& obstacles,
                                            GamePhase /* from */, GamePhase to) {
    // 获取安全报告
    auto report = getSafetyReport(x, obstacles);
    
    if(!report.is_safe) {
        return false;  // 不安全状态，禁止转移
    }
    
    // 阶段特定条件
    switch(to) {
        case GamePhase::PROBING:
            // 进入试探阶段需要可逆性保证
            return report.reversibility_guaranteed && report.min_distance > 5.0;
            
        case GamePhase::RESPONSE:
            // 进入响应阶段需要足够安全裕度
            return report.min_distance > 3.0 && report.time_to_collision > 3.0;
            
        case GamePhase::EXECUTION:
            // 进入执行阶段需要意图对齐（外部判断）
            return report.min_distance > 2.0 && report.time_to_collision > 2.0;
            
        default:
            return true;
    }
}

SafetyManager::SafetyReport SafetyManager::getSafetyReport(const State& x,
                                                           const std::vector<Obstacle>& obstacles) const {
    SafetyReport report;
    report.is_safe = true;
    report.min_distance = std::numeric_limits<double>::max();
    report.time_to_collision = std::numeric_limits<double>::max();
    report.reversibility_guaranteed = true;
    report.recommended_phase = GamePhase::OBSERVATION;

    double v = x(2);

    for(const auto& obs : obstacles) {
        double dx = x(0) - obs.x;
        double dy = x(1) - obs.y;
        double full_distance = std::sqrt(dx*dx + dy*dy);
        double distance = full_distance - obs.radius;
        
        report.min_distance = std::min(report.min_distance, distance);

        // 计算TTC：使用接近速度（相对速度在相对位置方向上的投影）
        double dvx = v * std::cos(x(3)) - obs.vx;
        double dvy = v * std::sin(x(3)) - obs.vy;
        // closing_speed > 0 表示两车正在靠近
        double closing_speed = (full_distance > 1e-6) ? 
            -(dx * dvx + dy * dvy) / full_distance : 0.0;

        if(closing_speed > 0.1) {
            double ttc = distance / closing_speed;
            report.time_to_collision = std::min(report.time_to_collision, ttc);
        }

        if(distance < params_.d_min) {
            report.is_safe = false;
        }

        // 检查可逆性：是否有足够距离减速到保守速度
        double v_cons = std::max(0.0, v * 0.5);
        double braking_distance = (v * v - v_cons * v_cons) / (2.0 * params_.a_max);
        if(distance < braking_distance + params_.d_min) {
            report.reversibility_guaranteed = false;
        }
    }

    // 推荐阶段
    if(report.min_distance > 10.0) {
        report.recommended_phase = GamePhase::OBSERVATION;
    } else if(report.min_distance > 5.0) {
        report.recommended_phase = GamePhase::PROBING;
    } else if(report.min_distance > 3.0) {
        report.recommended_phase = GamePhase::RESPONSE;
    } else {
        report.recommended_phase = GamePhase::EXECUTION;
    }
    
    return report;
}

} // namespace cbf
