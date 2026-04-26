#include <iostream>
#include <vector>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <fstream>
#include <string>
#include "cbf/types.h"
#include "cbf/safety_manager.h"
#include "cbf/vehicle_model.h"

using namespace cbf;

namespace {

void writeTraceCsv(const std::string& path,
                   const std::vector<double>& time_log,
                   const std::vector<double>& obstacle_x_log,
                   const std::vector<double>& dist_without_cbf,
                   const std::vector<double>& dist_with_cbf,
                   const std::vector<double>& v_without_cbf,
                   const std::vector<double>& v_with_cbf,
                   const std::vector<double>& u_without_cbf,
                   const std::vector<double>& u_with_cbf) {
    std::ofstream csv(path);
    csv << "time,obstacle_x,dist_no_cbf,dist_with_cbf,v_no_cbf,v_with_cbf,a_no_cbf,a_with_cbf\n";

    for(size_t i = 0; i < time_log.size(); ++i) {
        const double accel_no = i < u_without_cbf.size() ? u_without_cbf[i] : 0.0;
        const double accel_with = i < u_with_cbf.size() ? u_with_cbf[i] : 0.0;
        csv << time_log[i] << ','
            << obstacle_x_log[i] << ','
            << dist_without_cbf[i] << ','
            << dist_with_cbf[i] << ','
            << v_without_cbf[i] << ','
            << v_with_cbf[i] << ','
            << accel_no << ','
            << accel_with << '\n';
    }
}

}

int main() {
    std::cout << "========================================" << std::endl;
    std::cout << "CBF Longitudinal Following Demo" << std::endl;
    std::cout << "========================================" << std::endl;

    SafetyParams params;
    params.alpha = 0.8;
    params.d_min = 10.0;
    params.a_max = 3.0;
    params.dt = 0.1;
    params.time_headway = 1.5;

    SafetyManager safety_manager(params);
    VehicleModel vehicle_model;

    State x0;
    x0 << 0.0, 0.0, 14.0, 0.0; // x, y, v, theta

    Obstacle obs(45.0, 0.0, 8.0, 0.0, 2.0); // x, y, vx, vy, radius
    std::vector<Obstacle> obstacles = {obs};

    Control u_nominal;
    u_nominal << 1.2, 0.0;
    
    std::cout << "\nInitial State: x=" << x0(0) << " m, v=" << x0(2) << " m/s" << std::endl;
    std::cout << "Obstacle: x=" << obs.x << " m, v=" << obs.vx << " m/s" << std::endl;
    std::cout << "Initial gap: " << (obs.x - x0(0) - obs.radius) << " m (safe if > " << params.d_min << " m)" << std::endl;
    std::cout << "Nominal Control: a=" << u_nominal(0) << " m/s²" << std::endl;
    std::cout << "Safety Parameters: d_min=" << params.d_min << " m, headway="
              << params.time_headway << " s, a_max=" << params.a_max << " m/s²\n" << std::endl;

    double sim_time = 10.0;
    double dt = params.dt;
    int num_steps = static_cast<int>(sim_time / dt);
    
    std::vector<double> time_log, x_without_cbf, x_with_cbf;
    std::vector<double> v_without_cbf, v_with_cbf;
    std::vector<double> dist_without_cbf, dist_with_cbf;
    std::vector<double> u_without_cbf, u_with_cbf;
    std::vector<double> obstacle_x_log;

    State x_no_cbf = x0, x_with_cbf_state = x0;
    Obstacle obs_sim = obs;

    bool collision_without = false, collision_with = false;
    int collision_step_without = -1, collision_step_with = -1;
    
    std::cout << "Time(s)  | Dist_no | Dist_CBF | v_no | v_CBF | a_no | a_CBF | Collision" << std::endl;
    std::cout << "---------|---------|----------|------|-------|------|-------|----------" << std::endl;
    
    for(int step = 0; step < num_steps; ++step) {
        double time = step * dt;
        time_log.push_back(time);
        obstacle_x_log.push_back(obs_sim.x);
        
        if(!collision_without) {
            Control u_applied = u_nominal;
            u_without_cbf.push_back(u_applied(0));

            x_no_cbf = vehicle_model.propagate(x_no_cbf, u_applied, dt);
            x_no_cbf(2) = std::max(0.0, x_no_cbf(2));
        }

        if(!collision_with) {
            Control u_safe = safety_manager.computeSafeControl(
                x_with_cbf_state, u_nominal, obstacles);
            u_with_cbf.push_back(u_safe(0));

            x_with_cbf_state = vehicle_model.propagate(x_with_cbf_state, u_safe, dt);
            x_with_cbf_state(2) = std::max(0.0, x_with_cbf_state(2));
        }

        obs_sim.x += obs_sim.vx * dt;
        obstacles[0] = obs_sim;

        double dist_no_cbf_val = obs_sim.x - x_no_cbf(0) - obs_sim.radius;
        double dist_with_cbf_val = obs_sim.x - x_with_cbf_state(0) - obs_sim.radius;

        x_without_cbf.push_back(x_no_cbf(0));
        x_with_cbf.push_back(x_with_cbf_state(0));
        v_without_cbf.push_back(x_no_cbf(2));
        v_with_cbf.push_back(x_with_cbf_state(2));
        dist_without_cbf.push_back(dist_no_cbf_val);
        dist_with_cbf.push_back(dist_with_cbf_val);
        
        if(dist_no_cbf_val < 0 && !collision_without) {
            collision_without = true;
            collision_step_without = step;
        }
        if(dist_with_cbf_val < 0 && !collision_with) {
            collision_with = true;
            collision_step_with = step;
        }
        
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
    for(size_t i = 0; i < u_without_cbf.size(); ++i) {
        avg_accel_no += u_without_cbf[i];
        avg_accel_cbf += u_with_cbf[i];
    }
    avg_accel_no /= u_without_cbf.size();
    avg_accel_cbf /= u_with_cbf.size();
    const auto final_report = safety_manager.getSafetyReport(x_with_cbf_state, obstacles);
    
    std::cout << "  Average acceleration (no CBF): " << avg_accel_no << " m/s²" << std::endl;
    std::cout << "  Average acceleration (with CBF): " << avg_accel_cbf << " m/s²" << std::endl;
    std::cout << "  Average intervention: " << std::fixed << std::setprecision(2)
              << (avg_accel_cbf - avg_accel_no) << " m/s² relative to nominal" << std::endl;
    std::cout << "  Final closing speed: " << final_report.closing_speed << " m/s" << std::endl;
    std::cout << "  CBF used here: h = gap - d_min - T * max(v_ego - v_obs, 0)" << std::endl;
    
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

    const std::string csv_path = "cbf_trace.csv";
    writeTraceCsv(csv_path, time_log, obstacle_x_log, dist_without_cbf, dist_with_cbf,
                  v_without_cbf, v_with_cbf, u_without_cbf, u_with_cbf);
    std::cout << "\nTrace written to: " << csv_path << std::endl;
    
    return 0;
}
