// include/cbf/vehicle_model.h
#ifndef VEHICLE_MODEL_H
#define VEHICLE_MODEL_H

#include "cbf/types.h"

namespace cbf {

class VehicleModel {
public:
    VehicleModel();
    
    // 车辆状态导数: dx/dt = f(x) + g(x)*u
    State f(const State& x) const;           // 漂移场
    Eigen::Matrix<double, 4, 2> g(const State& x) const;  // 控制场

    // 状态传播
    State propagate(const State& x, const Control& u, double dt) const;
    
    // 获取保守状态（用于可逆性CBF）
    State getConservativeState(const State& x) const;
    
private:
    double wheelbase_;  // 轴距
};

} // namespace cbf

#endif // VEHICLE_MODEL_H
