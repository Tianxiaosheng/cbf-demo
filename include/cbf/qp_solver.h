// include/cbf/qp_solver.h
#ifndef QP_SOLVER_H
#define QP_SOLVER_H

#include "cbf/types.h"
#include <vector>

namespace cbf {

// CBF约束结构
struct CBFConstraint {
    double Lf_h;
    Eigen::RowVector2d Lg_h;
    double h;
    double alpha;
    
    CBFConstraint(double lf, const Eigen::RowVector2d& lg, double h_, double a)
        : Lf_h(lf), Lg_h(lg), h(h_), alpha(a) {}
};

class QPSolver {
public:
    QPSolver(const SafetyParams& params);
    
    // 求解CBF-QP问题
    QPResult solve(const Control& u_nom, 
                   const std::vector<CBFConstraint>& constraints);
    
    // 设置控制输入边界
    void setControlBounds(const Control& u_min, const Control& u_max);

private:
    SafetyParams params_;
    Control u_min_, u_max_;
    
    // 将名义加速度投影到满足 CBF 约束的区间
    Control projectToSafeControl(const Control& u_nom,
                                 const std::vector<CBFConstraint>& constraints);
    
    // 检查约束满足性
    bool checkConstraints(const Control& u, 
                         const std::vector<CBFConstraint>& constraints);
};

} // namespace cbf

#endif // QP_SOLVER_H
