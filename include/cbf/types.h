#ifndef CBF_TYPES_H
#define CBF_TYPES_H

#include <Eigen/Dense>
#include <vector>
#include <memory>

namespace cbf {

// 状态向量: [x, y, v, theta] 位置、速度、航向角
using State = Eigen::Vector4d;

// 控制输入: [a, delta] 加速度、方向盘转角
using Control = Eigen::Vector2d;

// 障碍物状态
struct Obstacle {
    double x;
    double y;
    double vx;
    double vy;
    double radius;
    
    Obstacle(double x_, double y_, double vx_, double vy_, double r_)
        : x(x_), y(y_), vx(vx_), vy(vy_), radius(r_) {}
};

// 安全参数配置
struct SafetyParams {
    double alpha;           // CBF衰减系数
    double d_min;           // 最小安全距离
    double v_max;           // 最大速度
    double a_max;           // 最大加速度
    double delta_max;       // 最大方向盘转角
    double dt;              // 时间步长
    
    SafetyParams() 
        : alpha(1.0), d_min(3.0), v_max(20.0), 
          a_max(3.0), delta_max(0.5), dt(0.1) {}
};

// 渐进式博弈阶段
enum class GamePhase {
    OBSERVATION,    // 观察阶段
    PROBING,        // 试探阶段
    RESPONSE,       // 响应阶段
    EXECUTION       // 执行阶段
};

// CBF约束类型
enum class CBFType {
    SAFETY,         // 标准安全CBF
    REVERSIBILITY   // 可逆性CBF
};

// 求解结果
struct QPResult {
    Control u_opt;
    bool feasible;
    double solve_time_ms;
    
    QPResult() : feasible(false), solve_time_ms(0.0) {}
};

} // namespace cbf

#endif // CBF_TYPES_H
