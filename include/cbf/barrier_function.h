// include/cbf/barrier_function.h
#ifndef BARRIER_FUNCTION_H
#define BARRIER_FUNCTION_H

#include "cbf/types.h"

namespace cbf {

class BarrierFunction {
public:
    BarrierFunction(const SafetyParams& params);
    
    // 纵向跟车安全函数
    double computeSafetyCBF(const State& x, const Obstacle& obs) const;

    // 计算李导数
    void computeLieDerivatives(const State& x, const Obstacle& obs,
                              double& Lf_h, Eigen::RowVector2d& Lg_h) const;

private:
    SafetyParams params_;
};

} // namespace cbf

#endif // BARRIER_FUNCTION_H
