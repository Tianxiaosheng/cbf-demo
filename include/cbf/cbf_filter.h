// include/cbf/cbf_filter.h
#ifndef CBF_FILTER_H
#define CBF_FILTER_H

#include "cbf/types.h"
#include "cbf/barrier_function.h"
#include "cbf/qp_solver.h"
#include "cbf/vehicle_model.h"

namespace cbf {

class CBFFilter {
public:
    CBFFilter(const SafetyParams& params);
    
    // 主接口：安全滤波
    QPResult filter(const State& x, const Control& u_nom, 
                   const std::vector<Obstacle>& obstacles,
                   GamePhase phase);
    
    // 设置当前阶段
    void setPhase(GamePhase phase) { current_phase_ = phase; }
    
    // 获取当前安全状态
    bool isSafe(const State& x, const std::vector<Obstacle>& obstacles) const;
    
    // 紧急制动控制
    Control getEmergencyBraking(const State& x) const;

private:
    SafetyParams params_;
    BarrierFunction barrier_;
    QPSolver solver_;
    VehicleModel model_;
    GamePhase current_phase_;
    
    // 构建CBF约束列表
    std::vector<CBFConstraint> buildConstraints(
        const State& x, 
        const std::vector<Obstacle>& obstacles,
        GamePhase phase);
};

} // namespace cbf

#endif // CBF_FILTER_H
