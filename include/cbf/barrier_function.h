// include/cbf/barrier_function.h
#ifndef BARRIER_FUNCTION_H
#define BARRIER_FUNCTION_H

#include "cbf/types.h"

namespace cbf {

class BarrierFunction {
public:
    BarrierFunction(const SafetyParams& params);
    
    // 计算标准安全CBF: h(x) = distance - d_min
    double computeSafetyCBF(const State& x, const Obstacle& obs) const;
    
    // 计算可逆性CBF: h_rev(x) = distance_to_conservative - d_min_rev
    double computeReversibilityCBF(const State& x, const State& x_conservative) const;
    
    // 计算李导数
    void computeLieDerivatives(const State& x, const Obstacle& obs,
                              double& Lf_h, Eigen::RowVector2d& Lg_h) const;
    
    void computeReversibilityLieDerivatives(const State& x, const State& x_cons,
                                           double& Lf_h, Eigen::RowVector2d& Lg_h) const;
    
    // 根据阶段获取CBF参数
    double getAlphaByPhase(GamePhase phase) const;

private:
    SafetyParams params_;
    double d_min_rev_;  // 可逆性最小距离
};

} // namespace cbf

#endif // BARRIER_FUNCTION_H
