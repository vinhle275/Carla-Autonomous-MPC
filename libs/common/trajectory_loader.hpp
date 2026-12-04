// ==============================================================================
// TRAJECTORY & SCENARIO CSV LOADER
// Modern C++20 | Fast CSV parsing (sync with help_functions.py)
// ==============================================================================

#pragma once

#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <iostream>
#include <cmath>
#include <cctype>
#include "frenet_utils.hpp"
#include "config_constants.hpp"

namespace av::data {

struct TrajectoryPoint {
    double x{0.0};
    double y{0.0};
    double theta_rad{0.0};
    double v_m_s{0.0};
    double s{0.0};
};

struct GlobalTrajectory {
    std::vector<double> x;
    std::vector<double> y;
    std::vector<double> theta;
    std::vector<double> v;
    std::vector<double> s;
    bool is_closed_loop{false};

    size_t size() const { return x.size(); }
    bool empty() const { return x.empty(); }
};

struct StaticObstacleRecord {
    double x{0.0};
    double y{0.0};
    double size{0.5};
};

struct MovingObstacleWaypoint {
    int32_t obstacle_id{0};
    int32_t wp_index{0};
    double x{0.0};
    double y{0.0};
    double speed_m_s{9.0};
    double trigger_dist_m{0.0};
};

class TrajectoryLoader {
public:
    static GlobalTrajectory load_reference_trajectory(const std::string& filepath,
                                                     bool override_v_ref = true,
                                                     double target_speed = av::config::TARGET_SPEED_MS) {
        GlobalTrajectory traj;
        std::ifstream file(filepath);
        if (!file.is_open()) {
            std::cerr << "[TRAJECTORY LOADER] Không thể mở file: " << filepath << std::endl;
            return traj;
        }

        std::string line;
        bool is_first_line = true;

        while (std::getline(file, line)) {
            if (line.empty()) continue;
            if (is_first_line) {
                is_first_line = false;
                // Đồng bộ với help_functions.py: nếu dòng đầu chứa ký tự chữ (header 'x,y,theta_rad,v_m_s') thì bỏ qua
                bool has_alpha = false;
                for (char ch : line) {
                    if (std::isalpha(static_cast<unsigned char>(ch)) && ch != 'e' && ch != 'E') {
                        has_alpha = true;
                        break;
                    }
                }
                if (has_alpha) continue;
            }

            std::stringstream ss(line);
            std::string item;
            std::vector<double> vals;
            while (std::getline(ss, item, ',')) {
                try {
                    vals.push_back(std::stod(item));
                } catch (...) {
                    break;
                }
            }
            if (vals.size() >= 4) {
                traj.x.push_back(vals[0]);
                traj.y.push_back(vals[1]);
                traj.theta.push_back(vals[2]);
                traj.v.push_back(vals[3]);
            }
        }

        if (traj.empty()) return traj;

        // Làm mịn góc hướng (np.unwrap)
        av::math::unwrap_angles(traj.theta);

        // Tự động nâng tốc độ tối đa lên target_speed nếu bật override_v_ref
        if (override_v_ref && !traj.v.empty()) {
            double max_v = *std::max_element(traj.v.begin(), traj.v.end());
            if (max_v > 0.0) {
                double scale = target_speed / max_v;
                for (auto& v_val : traj.v) {
                    v_val *= scale;
                }
            }
        }

        // Tính s_traj (độ dài cung tích lũy)
        traj.s.resize(traj.x.size(), 0.0);
        for (size_t i = 1; i < traj.x.size(); ++i) {
            double dx = traj.x[i] - traj.x[i - 1];
            double dy = traj.y[i] - traj.y[i - 1];
            traj.s[i] = traj.s[i - 1] + std::hypot(dx, dy);
        }

        // Làm mượt vận tốc vào cua theo độ cong dây cung hiệu dụng & quy hoạch Forward-Backward (đồng bộ help_functions.py)
        if (override_v_ref && traj.x.size() > 50) {
            size_t n = traj.x.size();
            std::vector<double> ds_step(n, 0.1);
            for (size_t i = 0; i + 1 < n; ++i) {
                ds_step[i] = std::hypot(traj.x[i + 1] - traj.x[i], traj.y[i + 1] - traj.y[i]);
            }
            ds_step[n - 1] = ds_step[n - 2];

            constexpr int win_k = 35;
            constexpr int pad_k = win_k / 2;
            std::vector<double> kappa_eff(n, 0.0);
            for (size_t i = 0; i < n; ++i) {
                size_t i_lo = (i >= static_cast<size_t>(pad_k)) ? (i - pad_k) : 0;
                size_t i_hi = std::min(n - 1, i + pad_k);
                double dth = std::abs(traj.theta[i_hi] - traj.theta[i_lo]);
                double ds = std::max(traj.s[i_hi] - traj.s[i_lo], 1.0);
                kappa_eff[i] = dth / ds;
            }

            constexpr double a_lat_comfort = 4.2;
            double v_max_target = *std::max_element(traj.v.begin(), traj.v.end());
            double v_min_corner = std::min(6.0, v_max_target);
            std::vector<double> v_smooth(n, v_max_target);
            for (size_t i = 0; i < n; ++i) {
                double vc = std::sqrt(a_lat_comfort / std::max(kappa_eff[i], 1e-4));
                v_smooth[i] = std::clamp(vc, v_min_corner, v_max_target);
            }

            // Chỉ làm phẳng "hố kép" (valley fill) bên trong phạm vi khúc cua (kappa_eff > 0.03)
            constexpr int pad_m = 30;
            std::vector<double> v_valley = v_smooth;
            for (size_t i = 0; i < n; ++i) {
                if (kappa_eff[i] > 0.03) {
                    size_t j_lo = (i >= static_cast<size_t>(pad_m)) ? (i - pad_m) : 0;
                    size_t j_hi = std::min(n - 1, i + pad_m);
                    double vmin = v_smooth[i];
                    for (size_t j = j_lo; j <= j_hi; ++j) {
                        vmin = std::min(vmin, v_smooth[j]);
                    }
                    v_valley[i] = vmin;
                }
            }

            constexpr double a_dec_smooth = 3.5;
            constexpr double a_acc_smooth = 4.5;
            for (int i = static_cast<int>(n) - 2; i >= 0; --i) {
                v_valley[i] = std::min(v_valley[i], std::sqrt(v_valley[i + 1] * v_valley[i + 1] + 2.0 * a_dec_smooth * ds_step[i]));
            }
            for (size_t i = 1; i < n; ++i) {
                v_valley[i] = std::min(v_valley[i], std::sqrt(v_valley[i - 1] * v_valley[i - 1] + 2.0 * a_acc_smooth * ds_step[i - 1]));
            }
            traj.v = std::move(v_valley);
        }

        // Kiểm tra quỹ đạo khép kín
        double end_dist = std::hypot(traj.x.back() - traj.x.front(), traj.y.back() - traj.y.front());
        traj.is_closed_loop = (end_dist < 2.0);

        std::cout << "[TRAJECTORY LOADER] Nạp thành công " << traj.size()
                  << " waypoints từ " << filepath << " (Tổng chiều dài: "
                  << traj.s.back() << "m)" << std::endl;
        return traj;
    }

    static std::vector<StaticObstacleRecord> load_static_obstacles(const std::string& filepath) {
        std::vector<StaticObstacleRecord> obstacles;
        std::ifstream file(filepath);
        if (!file.is_open()) return obstacles;

        std::string line;
        if (!std::getline(file, line)) return obstacles; // Skip header

        while (std::getline(file, line)) {
            if (line.empty()) continue;
            std::stringstream ss(line);
            std::string item;
            std::vector<double> vals;
            while (std::getline(ss, item, ',')) {
                try {
                    vals.push_back(std::stod(item));
                } catch (...) {
                    break;
                }
            }
            if (vals.size() >= 2) {
                StaticObstacleRecord rec;
                rec.x = vals[0];
                rec.y = vals[1];
                rec.size = (vals.size() >= 3) ? vals[2] : 0.5;
                obstacles.push_back(rec);
            }
        }
        std::cout << "[SCENARIO LOADER] Nạp " << obstacles.size()
                  << " vật cản tĩnh từ " << filepath << std::endl;
        return obstacles;
    }

    static std::vector<MovingObstacleWaypoint> load_moving_obstacles(const std::string& filepath) {
        std::vector<MovingObstacleWaypoint> wps;
        std::ifstream file(filepath);
        if (!file.is_open()) return wps;

        std::string line;
        if (!std::getline(file, line)) return wps; // Skip header

        while (std::getline(file, line)) {
            if (line.empty()) continue;
            std::stringstream ss(line);
            std::string item;
            std::vector<std::string> tokens;
            while (std::getline(ss, item, ',')) {
                tokens.push_back(item);
            }
            if (tokens.size() >= 5) {
                try {
                    MovingObstacleWaypoint mw;
                    mw.obstacle_id = std::stoi(tokens[0]);
                    mw.wp_index = std::stoi(tokens[1]);
                    mw.x = std::stod(tokens[2]);
                    mw.y = std::stod(tokens[3]);
                    mw.speed_m_s = std::stod(tokens[4]);
                    mw.trigger_dist_m = (tokens.size() >= 6 && !tokens[5].empty()) ? std::stod(tokens[5]) : 0.0;
                    wps.push_back(mw);
                } catch (...) {}
            }
        }
        std::cout << "[SCENARIO LOADER] Nạp " << wps.size()
                  << " waypoints vật cản di động từ " << filepath << std::endl;
        return wps;
    }
};

} // namespace av::data
