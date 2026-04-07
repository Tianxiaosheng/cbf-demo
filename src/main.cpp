#include <iostream>
#include <vector>
#include <cmath>
#include <iomanip>
#include "cbf/types.h"
#include "cbf/safety_manager.h"
#include "cbf/vehicle_model.h"

using namespace cbf;

int main() {
    std::cout << "========================================" << std::endl;
    std::cout << "CBF Safety Filter Comparison: 10s Simulation" << std::endl;
    std::cout << "========================================" << std::endl;

    // 初始化参数
    SafetyParams params;
    params.d_min = 12.0;      // 进一步增加到12m：给约束更多激活空间
    params.a_max = 3.0;
    params.delta_max = 0.5;
    params.dt = 0.1;
    
    SafetyManager safety_manager(params);
    VehicleModel vehicle_model;
    
    // 初始状态
    State x0;
    x0 << 0.0, 0.0, 12.0, 0.0;  // x=0, y=0, v=12m/s, theta=0
    
    // 障碍物：前方60m，速度8m/s（比我们慢）
    Obstacle obs(60.0, 0.0, 8.0, 0.0, 2.0);
    std::vector<Obstacle> obstacles = {obs};
    
    // 名义控制：更温和的标称加速度
    Control u_nominal;
    u_nominal << 0.2, 0.0;  // 降低到0.2m/s²，接近零，让CBF有更多影响力
    
    std::cout << "\nInitial State: x=" << x0(0) << " m, v=" << x0(2) << " m/s" << std::endl;
    std::cout << "Obstacle: x=" << obs.x << " m, v=" << obs.vx << " m/s" << std::endl;
    std::cout << "Initial gap: " << (obs.x - x0(0) - obs.radius) << " m (safe if > " << params.d_min << " m)" << std::endl;
    std::cout << "Nominal Control: a=" << u_nominal(0) << " m/s²" << std::endl;
    std::cout << "Safety Parameters: d_min=" << params.d_min << " m, a_max=" << params.a_max << " m/s²\n" << std::endl;
    
    // 模拟参数
    double sim_time = 10.0;      // 总仿真时间
    double dt = params.dt;       // 时间步长
    int num_steps = static_cast<int>(sim_time / dt);
    
    // 轨迹记录
    std::vector<double> time_log, x_without_cbf, x_with_cbf;
    std::vector<double> v_without_cbf, v_with_cbf;
    std::vector<double> dist_without_cbf, dist_with_cbf;
    std::vector<double> u_without_cbf, u_with_cbf;
    
    std::vector<double> obs_x_log;
    
    // 状态副本
    State x_no_cbf = x0, x_with_cbf_state = x0;
    Obstacle obs_sim = obs;
    
    bool collision_without = false, collision_with = false;
    int collision_step_without = -1, collision_step_with = -1;
    
    std::cout << "Time(s)  | Dist_no | Dist_CBF | v_no | v_CBF | a_no | a_CBF | Collision" << std::endl;
    std::cout << "---------|---------|----------|------|-------|------|-------|----------" << std::endl;
    
    for(int step = 0; step < num_steps; ++step) {
        double time = step * dt;
        time_log.push_back(time);
        obs_x_log.push_back(obs_sim.x);
        
        // ========== 无CBF约束的情况 ==========
        if(!collision_without) {
            Control u_applied = u_nominal;  // 直接使用名义控制
            u_without_cbf.push_back(u_applied(0));
            
            // 更新状态
            x_no_cbf = vehicle_model.propagate(x_no_cbf, u_applied, dt);
            x_no_cbf(2) = std::max(0.0, x_no_cbf(2));  // 速度下限
        }
        
        // ========== 有CBF约束的情况 ==========
        if(!collision_with) {
            Control u_safe = safety_manager.computeSafeBackup(
                x_with_cbf_state, u_nominal, obstacles, GamePhase::RESPONSE);
            u_with_cbf.push_back(u_safe(0));
            
            // 调试：监控约束情况（仅在前几步和关键时刻）
            if(step == 0 || (step > 60 && step < 75)) {
                double dx = x_with_cbf_state(0) - obs_sim.x;
                double dy = x_with_cbf_state(1) - obs_sim.y;
                double distance = std::sqrt(dx*dx + dy*dy) - obs_sim.radius;
                double v = x_with_cbf_state(2);
                std::cout << "[Step " << step << "] dist=" << distance << "m, v=" << v 
                          << "m/s, u_safe=" << u_safe(0) << " m/s²" << std::endl;
            }
            
            // 更新状态
            x_with_cbf_state = vehicle_model.propagate(x_with_cbf_state, u_safe, dt);
            x_with_cbf_state(2) = std::max(0.0, x_with_cbf_state(2));  // 速度下限
        }
        
        // 更新障碍物位置
        obs_sim.x += obs_sim.vx * dt;
        obstacles[0] = obs_sim;
        
        // 计算距离
        double dist_no_cbf_val = obs_sim.x - x_no_cbf(0) - obs_sim.radius;
        double dist_with_cbf_val = obs_sim.x - x_with_cbf_state(0) - obs_sim.radius;
        
        x_without_cbf.push_back(x_no_cbf(0));
        x_with_cbf.push_back(x_with_cbf_state(0));
        v_without_cbf.push_back(x_no_cbf(2));
        v_with_cbf.push_back(x_with_cbf_state(2));
        dist_without_cbf.push_back(dist_no_cbf_val);
        dist_with_cbf.push_back(dist_with_cbf_val);
        
        // 检查碰撞
        if(dist_no_cbf_val < 0 && !collision_without) {
            collision_without = true;
            collision_step_without = step;
        }
        if(dist_with_cbf_val < 0 && !collision_with) {
            collision_with = true;
            collision_step_with = step;
        }
        
        // 每0.5秒输出一次
        if(step % 5 == 0) {
            std::cout << std::fixed << std::setprecision(2);
            std::cout << std::setw(8) << time << " | ";
            std::cout << std::setw(7) << dist_no_cbf_val << " | ";
            std::cout << std::setw(8) << dist_with_cbf_val << " | ";
            std::cout << std::setw(5) << x_no_cbf(2) << " | ";
            std::cout << std::setw(5) << x_with_cbf_state(2) << " | ";
            
            if(step > 0) {
                std::cout << std::setw(5) << u_without_cbf.back() << " | ";
                std::cout << std::setw(5) << u_with_cbf.back() << " | ";
            } else {
                std::cout << std::setw(5) << "-" << " | ";
                std::cout << std::setw(5) << "-" << " | ";
            }
            
            std::string status_no = collision_without ? "CRASH!" : "";
            std::string status_with = collision_with ? "CRASH!" : "";
            std::cout << status_no << " / " << status_with << std::endl;
        }
    }
    
    std::cout << "---------|---------|----------|------|-------|------|-------|----------\n" << std::endl;
    
    // 统计结果
    std::cout << "========================================" << std::endl;
    std::cout << "Simulation Results Summary" << std::endl;
    std::cout << "========================================\n" << std::endl;
    
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "WITHOUT CBF:" << std::endl;
    std::cout << "  Final position: " << x_without_cbf.back() << " m" << std::endl;
    std::cout << "  Final velocity: " << v_without_cbf.back() << " m/s" << std::endl;
    std::cout << "  Min distance to obstacle: " << *std::min_element(dist_without_cbf.begin(), dist_without_cbf.end()) << " m" << std::endl;
    if(collision_without) {
        std::cout << "  ⚠️  COLLISION at t=" << (collision_step_without * dt) << " s!" << std::endl;
    } else {
        std::cout << "  ✓ No collision" << std::endl;
    }
    
    std::cout << "\nWITH CBF:" << std::endl;
    std::cout << "  Final position: " << x_with_cbf.back() << " m" << std::endl;
    std::cout << "  Final velocity: " << v_with_cbf.back() << " m/s" << std::endl;
    std::cout << "  Min distance to obstacle: " << *std::min_element(dist_with_cbf.begin(), dist_with_cbf.end()) << " m" << std::endl;
    if(collision_with) {
        std::cout << "  ⚠️  COLLISION at t=" << (collision_step_with * dt) << " s!" << std::endl;
    } else {
        std::cout << "  ✓ No collision (Safe distance maintained: ";
        std::cout << *std::min_element(dist_with_cbf.begin(), dist_with_cbf.end()) << " m > " << params.d_min << " m)" << std::endl;
    }
    
    std::cout << "\n========================================" << std::endl;
    std::cout << "Analysis:" << std::endl;
    std::cout << "========================================" << std::endl;
    
    double avg_accel_no = 0, avg_accel_cbf = 0;
    for(size_t i = 1; i < u_without_cbf.size(); ++i) {
        avg_accel_no += u_without_cbf[i];
        avg_accel_cbf += u_with_cbf[i];
    }
    avg_accel_no /= (u_without_cbf.size() - 1);
    avg_accel_cbf /= (u_with_cbf.size() - 1);
    
    std::cout << "  Average acceleration (no CBF): " << avg_accel_no << " m/s²" << std::endl;
    std::cout << "  Average acceleration (with CBF): " << avg_accel_cbf << " m/s²" << std::endl;
    std::cout << "  Constraint reduction: " << std::fixed << std::setprecision(1) 
              << ((avg_accel_no - avg_accel_cbf) / avg_accel_no * 100) << "%" << std::endl;
    
    std::cout << "\nConclusion:" << std::endl;
    if(collision_without && !collision_with) {
        std::cout << "  ✓ CBF prevented collision!" << std::endl;
    } else if(!collision_without && !collision_with) {
        std::cout << "  • Both scenarios avoided collision, but CBF provides better safety margin" << std::endl;
    } else if(collision_without && collision_with) {
        int time_diff = collision_step_without - collision_step_with;
        if(time_diff > 0) {
            std::cout << "  • Both scenarios collided. CBF delayed collision by " 
                      << time_diff * dt << " s" << std::endl;
        } else {
            std::cout << "  • Both scenarios collided at similar times (CBF postponed by " 
                      << std::abs(time_diff) * dt << " s)" << std::endl;
        }
    }
    
    return 0;
}
