// include/cbf/safety_manager.h
#ifndef SAFETY_MANAGER_H
#define SAFETY_MANAGER_H

#include "cbf/cbf_filter.h"

namespace cbf {

// 安全管理层：协调渐进式博弈各阶段的安全策略
class SafetyManager {
public:
    SafetyManager(const SafetyParams& params);
    
    // 主接口：生成安全保底策略
    Control computeSafeBackup(const State& x, 
                             const Control& u_nominal,
                             const std::vector<Obstacle>& obstacles,
                             GamePhase phase);
    
    // 阶段转移检查
    bool canTransitionTo(const State& x, 
                        const std::vector<Obstacle>& obstacles,
                        GamePhase from, GamePhase to);
    
    // 获取安全状态报告
    struct SafetyReport {
        bool is_safe;
        double min_distance;
        double time_to_collision;
        bool reversibility_guaranteed;
        GamePhase recommended_phase;
    };
    
    SafetyReport getSafetyReport(const State& x,
                                const std::vector<Obstacle>& obstacles) const;

private:
    CBFFilter cbf_filter_;
    SafetyParams params_;
    
    // 阶段转移条件
    bool checkTransitionCondition(const State& x,
                                 const std::vector<Obstacle>& obstacles,
                                 GamePhase from, GamePhase to);
};

} // namespace cbf

#endif // SAFETY_MANAGER_H
