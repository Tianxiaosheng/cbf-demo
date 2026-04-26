// include/cbf/safety_manager.h
#ifndef SAFETY_MANAGER_H
#define SAFETY_MANAGER_H

#include "cbf/cbf_filter.h"

namespace cbf {

// 安全管理层：提供教学版 demo 的单一入口
class SafetyManager {
public:
    SafetyManager(const SafetyParams& params);
    
    // 主接口：根据名义控制生成安全控制
    Control computeSafeControl(const State& x, 
                              const Control& u_nominal,
                              const std::vector<Obstacle>& obstacles);
    
    // 获取安全状态报告
    struct SafetyReport {
        bool is_safe;
        double min_distance;
        double time_to_collision;
        double closing_speed;
    };
    
    SafetyReport getSafetyReport(const State& x,
                                const std::vector<Obstacle>& obstacles) const;

private:
    CBFFilter cbf_filter_;
    SafetyParams params_;
};

} // namespace cbf

#endif // SAFETY_MANAGER_H
