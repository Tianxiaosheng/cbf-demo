#include <iostream>
#include <vector>
#include <cmath>
#include "cbf/types.h"
#include "cbf/safety_manager.h"

using namespace cbf;

int main() {
    std::cout << "========================================" << std::endl;
    std::cout << "CBF Safety Filter Demo for Progressive Game" << std::endl;
    std::cout << "========================================" << std::endl;

    // 1. 初始化参数
    SafetyParams params;
    params.alpha = 1.0;
    params.d_min = 3.0;
    params.a_max = 3.0;
    params.delta_max = 0.5;
    params.dt = 0.1;
    
    SafetyManager safety_manager(params);
    
    // 2. 初始状态
    State x;
    x << 0.0, 0.0, 10.0, 0.0;  // x=0, y=0, v=10m/s, theta=0
    
    // 3. 定义障碍物（前方车辆）
    std::vector<Obstacle> obstacles;
    obstacles.emplace_back(30.0, 0.0, 8.0, 0.0, 2.0);  // 前方30m，速度8m/s

    // 4. 名义控制（来自上层博弈策略）
    Control u_nominal;
    u_nominal << 1.0, 0.1;  // 期望加速1m/s²，轻微转向

    std::cout << "\nInitial State: x=" << x(0) << ", y=" << x(1) 
              << ", v=" << x(2) << ", theta=" << x(3) << std::endl;
    std::cout << "Nominal Control: a=" << u_nominal(0) 
              << ", delta=" << u_nominal(1) << std::endl;
    std::cout << "Obstacle: x=" << obstacles[0].x << ", y=" << obstacles[0].y 
              << ", v=" << obstacles[0].vx << std::endl;

    // 5. 模拟渐进式博弈各阶段
    std::vector<GamePhase> phases = {
        GamePhase::OBSERVATION,
        GamePhase::PROBING,
        GamePhase::RESPONSE,
        GamePhase::EXECUTION
    };

    for(auto phase : phases) {
        std::cout << "\n----------------------------------------" << std::endl;
        std::cout << "Phase: ";
        switch(phase) {
            case GamePhase::OBSERVATION: std::cout << "OBSERVATION"; break;
            case GamePhase::PROBING: std::cout << "PROBING"; break;
            case GamePhase::RESPONSE: std::cout << "RESPONSE"; break;
            case GamePhase::EXECUTION: std::cout << "EXECUTION"; break;
        }
        std::cout << std::endl;

        // 获取安全报告
        auto report = safety_manager.getSafetyReport(x, obstacles);
        std::cout << "Safety Report:" << std::endl;
        std::cout << "  Is Safe: " << (report.is_safe ? "Yes" : "No") << std::endl;
        std::cout << "  Min Distance: " << report.min_distance << " m" << std::endl;
        std::cout << "  Time to Collision: " << report.time_to_collision << " s" << std::endl;
        std::cout << "  Recommended Phase: " << static_cast<int>(report.recommended_phase) << std::endl;

        // 计算安全控制
        Control u_safe = safety_manager.computeSafeBackup(x, u_nominal, obstacles, phase);
        std::cout << "Safe Control: a=" << u_safe(0) << ", delta=" << u_safe(1) << std::endl;

        // 检查阶段转移
        if(phase != GamePhase::EXECUTION) {
            GamePhase next_phase = static_cast<GamePhase>(static_cast<int>(phase) + 1);
            bool can_transition = safety_manager.canTransitionTo(x, obstacles, phase, next_phase);
            std::cout << "Can transition to next phase: " 
                      << (can_transition ? "Yes" : "No") << std::endl;
        }

        // 模拟状态更新（简化）
        x(0) += x(2) * 0.1;  // x = x + v*dt
        x(2) += u_safe(0) * 0.1;  // v = v + a*dt
        x(2) = std::max(0.0, x(2));  // 速度非负

        // 障碍物也移动
        obstacles[0].x += obstacles[0].vx * 0.1;
    }

    // 6. 测试紧急情况
    std::cout << "\n========================================" << std::endl;
    std::cout << "Emergency Scenario Test" << std::endl;
    std::cout << "========================================" << std::endl;
    
    // 设置危险状态：非常接近障碍物
    x << 25.0, 0.0, 15.0, 0.0;  // 距离障碍物仅5m（减去半径后3m）
    obstacles[0].x = 30.0;
    
    std::cout << "\nDangerous State: distance = " 
              << (obstacles[0].x - x(0) - obstacles[0].radius) << " m" << std::endl;
    
    Control u_emergency = safety_manager.computeSafeBackup(
        x, u_nominal, obstacles, GamePhase::EXECUTION);
    std::cout << "Emergency Control: a=" << u_emergency(0) 
              << ", delta=" << u_emergency(1) << std::endl;
    
    std::cout << "\nDemo completed successfully!" << std::endl;
    
    return 0;
}
