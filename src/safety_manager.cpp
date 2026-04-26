// src/safety_manager.cpp
#include "cbf/safety_manager.h"
#include <algorithm>
#include <iostream>
#include <cmath>
#include <limits>

namespace cbf {

SafetyManager::SafetyManager(const SafetyParams& params)
    : cbf_filter_(params), params_(params) {}

Control SafetyManager::computeSafeControl(const State& x,
                                         const Control& u_nominal,
                                         const std::vector<Obstacle>& obstacles) {
    QPResult result = cbf_filter_.filter(x, u_nominal, obstacles);

    // 记录性能指标
    static int call_count = 0;
    if(++call_count % 100 == 0) {
        std::cout << "[SafetyManager] QP solve time: " 
                  << result.solve_time_ms << " ms" << std::endl;
    }
    
    return result.u_opt;
}

SafetyManager::SafetyReport SafetyManager::getSafetyReport(const State& x,
                                                           const std::vector<Obstacle>& obstacles) const {
    SafetyReport report;
    report.is_safe = true;
    report.min_distance = std::numeric_limits<double>::max();
    report.time_to_collision = std::numeric_limits<double>::max();
    report.closing_speed = 0.0;

    const double ego_speed_x = x(2) * std::cos(x(3));

    for(const auto& obs : obstacles) {
        const double gap = obs.x - x(0) - obs.radius;
        const double closing_speed = std::max(0.0, ego_speed_x - obs.vx);
        report.closing_speed = std::max(report.closing_speed, closing_speed);
        
        report.min_distance = std::min(report.min_distance, gap);

        if(closing_speed > 0.1) {
            const double ttc = gap / closing_speed;
            report.time_to_collision = std::min(report.time_to_collision, ttc);
        }

        if(gap <= 0.0) {
            report.is_safe = false;
        }
    }
    
    return report;
}

} // namespace cbf
