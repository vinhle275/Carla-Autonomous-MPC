#include "mpc/stub_mpc_controller.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

#include "common/autosar_types.hpp"
#include "common/config_constants.hpp"
#include "common/frenet_utils.hpp"
#include "mpc_core/linearized_mpc_controller.hpp"
#include "perception_core/obstacle_detector.hpp"
#include "perception_core/road_corridor.hpp"
#include "perception_core/yellow_line_detector.hpp"
#include "safety_guard/emergency_safety_manager.hpp"

namespace mpc {

struct StubMpcController::Impl {
    av::perception::RoadCorridorTracker corridor_tracker;
    av::perception::ObstacleDetector obstacle_detector;
    av::perception::YellowLineDetector yellow_detector;
    av::safety::EmergencySafetyManager safety_manager;
    av::mpc::LinearizedMpcController solver{av::config::MPC_N, av::config::DT_MPC};

    std::vector<double> traj_x;
    std::vector<double> traj_y;
    std::vector<double> traj_theta;
    std::vector<double> traj_v;
    std::vector<double> traj_s;
    bool has_trajectory{false};
    size_t current_idx{0};

    std::chrono::steady_clock::time_point last_cycle_clock{};
    bool has_prev_clock{false};
    double prev_accel_cmd{0.0};
    double last_valid_steer_rad{0.0};

    void ApplyPendingTrajectory(const TrajectoryList& trajectory, double current_speed_ms)
    {
        if (trajectory.empty()) {
            return;
        }

        TrajectoryList padded = trajectory;
        if (padded.size() == 1) {
            TrajectoryPoint p1 = padded.front();
            p1.x += 2.0 * std::cos(p1.yaw);
            p1.y += 2.0 * std::sin(p1.yaw);
            padded.push_back(p1);
        }

        const size_t n = padded.size();
        traj_x.resize(n);
        traj_y.resize(n);
        traj_theta.resize(n);
        traj_v.resize(n);
        traj_s.assign(n, 0.0);

        for (size_t i = 0; i < n; ++i) {
            traj_x[i]     = padded[i].x;
            traj_y[i]     = padded[i].y;
            traj_theta[i] = padded[i].yaw;
            traj_v[i]     = padded[i].v_ref;
            if (i > 0) {
                traj_s[i] = traj_s[i - 1] +
                    std::hypot(traj_x[i] - traj_x[i - 1], traj_y[i] - traj_y[i - 1]);
            }
        }

        av::math::unwrap_angles(traj_theta);
        corridor_tracker.build_trajectory_corridor(traj_x, traj_y, traj_theta, traj_s);

        std::vector<std::string> cache_candidates;
        if (const char* env_cache = std::getenv("MPC_CORRIDOR_CACHE")) {
            if (env_cache[0] != '\0') {
                cache_candidates.emplace_back(env_cache);
            }
        }
        cache_candidates.emplace_back("/workspace/Carla-Autonomous-MPC/adaptive_autosar/runtime/opendrive_corridor_cache.csv");
        cache_candidates.emplace_back("adaptive_autosar/runtime/opendrive_corridor_cache.csv");
        cache_candidates.emplace_back("../configs/trajectories/opendrive_corridor_cache.csv");
        cache_candidates.emplace_back("/workspace/mpc_upstream/configs/trajectories/opendrive_corridor_cache.csv");

        for (const auto& path : cache_candidates) {
            if (corridor_tracker.load_opendrive_corridor_cache(path)) {
                break;
            }
        }

        solver.set_global_trajectory(traj_x, traj_y, traj_theta, traj_v);
        solver.set_corridor_tracker(&corridor_tracker);
        obstacle_detector.clear_memory();
        safety_manager.reset();
        yellow_detector.reset_hold();
        current_idx = 0;
        has_trajectory = true;
        if (current_speed_ms < 0.2) {
            prev_accel_cmd = 0.0;
        }
    }
};

StubMpcController::StubMpcController()
    : m_impl(std::make_unique<Impl>())
{
    if (const char* env_timeout = std::getenv("MPC_POSE_TIMEOUT_MS")) {
        if (env_timeout[0] != '\0') {
            try {
                m_poseTimeoutMs = std::clamp(std::stod(env_timeout), 50.0, 5000.0);
            } catch (...) {
                m_poseTimeoutMs = 200.0;
            }
        }
    }
}

StubMpcController::~StubMpcController() = default;

void StubMpcController::UpdateVehicleState(const TrajectoryPoint& state)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_currentState = state;
    m_hasState = true;
    m_lastStateRxClock = std::chrono::steady_clock::now();
}

void StubMpcController::UpdateObstacles(const ObstacleActorList& obstacles)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_latestObstacles = obstacles;
}

void StubMpcController::UpdateRoadCorridor(const RoadCorridorState& corridor)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_latestCorridor = corridor;
    m_hasLiveCorridor = true;
}

void StubMpcController::UpdateReferenceTrajectory(const TrajectoryList& trajectory)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (trajectory.empty()) {
        return;
    }

    if (m_hasTrajectory && m_referenceTrajectory.size() == trajectory.size()) {
        const auto& old_first = m_referenceTrajectory.front();
        const auto& new_first = trajectory.front();
        const auto& old_last  = m_referenceTrajectory.back();
        const auto& new_last  = trajectory.back();
        if (std::hypot(old_first.x - new_first.x, old_first.y - new_first.y) < 1e-4 &&
            std::hypot(old_last.x - new_last.x, old_last.y - new_last.y) < 1e-4) {
            m_referenceTrajectory = trajectory;
            return;
        }
    }

    m_referenceTrajectory = trajectory;
    m_pendingTrajectory = trajectory;
    m_hasPendingTrajectory = true;
    m_hasTrajectory = true;
}

bool StubMpcController::HasVehicleState() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_hasState;
}

double StubMpcController::GetLastSolveTimeMs() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastSolveTimeMs;
}

bool StubMpcController::IsLastSolveSuccess() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastSolveSuccess;
}

std::size_t StubMpcController::GetDetectedObstacleCount() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastObstacleCount;
}

double StubMpcController::GetYellowLineDistanceM() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastYellowDistanceM;
}

bool StubMpcController::IsEmergencyBrakeActive() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastEmergency;
}

bool StubMpcController::IsRoadblockActive() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastRoadblock;
}

bool StubMpcController::IsWatchdogTripped() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_lastWatchdogTripped;
}

VehicleControlCmd StubMpcController::ComputeControlCommand()
{
    // 1. Short critical section: snapshot inputs & release mutex before heavy MPC math
    bool has_state = false;
    TrajectoryPoint state{};
    std::chrono::steady_clock::time_point last_state_rx_clock{};
    double pose_timeout_ms = 200.0;
    ObstacleActorList obstacles;
    bool has_live_corridor = false;
    RoadCorridorState corridor{};
    bool has_pending_traj = false;
    TrajectoryList pending_traj;

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        ++m_stepCounter;
        has_state = m_hasState;
        state = m_currentState;
        last_state_rx_clock = m_lastStateRxClock;
        pose_timeout_ms = m_poseTimeoutMs;
        obstacles = m_latestObstacles;
        has_live_corridor = m_hasLiveCorridor;
        corridor = m_latestCorridor;
        if (m_hasPendingTrajectory) {
            has_pending_traj = true;
            pending_traj = std::move(m_pendingTrajectory);
            m_pendingTrajectory.clear();
            m_hasPendingTrajectory = false;
        }
    }

    if (has_pending_traj) {
        m_impl->ApplyPendingTrajectory(pending_traj, has_state ? state.v_ref : 0.0);
    }

    VehicleControlCmd cmd{};
    cmd.steering_angle = 0.0f;
    cmd.acceleration   = 0.0f;

    auto publish_telemetry = [this](double solve_ms, bool solve_ok, std::size_t obs_cnt,
                                    double yellow_d, bool emg, bool rb, bool wd) {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_lastSolveTimeMs = solve_ms;
        m_lastSolveSuccess = solve_ok;
        m_lastObstacleCount = obs_cnt;
        m_lastYellowDistanceM = yellow_d;
        m_lastEmergency = emg;
        m_lastRoadblock = rb;
        m_lastWatchdogTripped = wd;
    };

    if (!has_state || !m_impl->has_trajectory || m_impl->traj_x.size() < 2) {
        publish_telemetry(0.0, false, 0, 1.75, false, false, false);
        return cmd;
    }

    const auto t_now = std::chrono::steady_clock::now();
    double dt_loop = av::config::DT_CORE;
    if (m_impl->has_prev_clock) {
        dt_loop = std::chrono::duration<double>(t_now - m_impl->last_cycle_clock).count();
        dt_loop = std::clamp(dt_loop, 0.01, 0.15);
    }
    m_impl->last_cycle_clock = t_now;
    m_impl->has_prev_clock = true;

    // 2. Stale-pose Watchdog guard (200 ms default): fail-safe brake holding last valid steer
    const double pose_age_ms = std::chrono::duration<double, std::milli>(t_now - last_state_rx_clock).count();
    if (pose_age_ms > pose_timeout_ms) {
        const double safe_steer = std::clamp(
            m_impl->last_valid_steer_rad, -av::config::MAX_WHEEL_ANGLE_RAD, av::config::MAX_WHEEL_ANGLE_RAD);
        const double safe_accel = av::config::MAX_BRAKING_MS2;
        m_impl->prev_accel_cmd = safe_accel;
        cmd.steering_angle = static_cast<float>(safe_steer);
        cmd.acceleration   = static_cast<float>(safe_accel);
        publish_telemetry(0.0, false, 0, m_lastYellowDistanceM, true, m_impl->solver.is_roadblock(), true);
        return cmd;
    }

    const double x0         = state.x;
    const double y0         = state.y;
    const double theta0_raw = state.yaw;
    const double v0         = state.v_ref;

    if (m_impl->current_idx < m_impl->traj_x.size()) {
        const double dist_to_hint = std::hypot(
            x0 - m_impl->traj_x[m_impl->current_idx],
            y0 - m_impl->traj_y[m_impl->current_idx]);
        if (dist_to_hint > 10.0) {
            m_impl->current_idx = 0;
            m_impl->solver.reset_nominal(false);
            m_impl->obstacle_detector.clear_memory();
            m_impl->safety_manager.reset();
        }
    }

    const auto proj = av::math::project_to_frenet(
        x0, y0,
        m_impl->traj_x, m_impl->traj_y, m_impl->traj_theta, m_impl->traj_s,
        m_impl->current_idx);
    m_impl->current_idx = proj.closest_idx;

    // 3. Smooth destination stop (rate-limited to avoid jerk spikes at goal)
    if (m_impl->current_idx >= m_impl->traj_x.size() - 2) {
        const double target_a = (v0 > 0.25) ? -2.2 : -0.74;
        const double max_da = 4.5 * dt_loop;
        const double smooth_a = std::clamp(
            target_a, m_impl->prev_accel_cmd - max_da, m_impl->prev_accel_cmd + max_da);
        const double accel_clamped = std::clamp(
            smooth_a, av::config::MAX_BRAKING_MS2, av::config::MAX_ACCELERATION_MS2);
        m_impl->prev_accel_cmd = accel_clamped;
        m_impl->last_valid_steer_rad = 0.0;
        cmd.steering_angle = 0.0f;
        cmd.acceleration   = static_cast<float>(accel_clamped);
        publish_telemetry(0.0, true, 0, 1.75, false, false, false);
        return cmd;
    }

    std::vector<double> x_ref, y_ref, theta_ref, v_ref;
    av::math::get_ref_trajectory(
        m_impl->traj_x, m_impl->traj_y, m_impl->traj_theta, m_impl->traj_v, m_impl->traj_s,
        m_impl->current_idx, x0, y0, av::config::MPC_N, av::config::DT_MPC,
        x_ref, y_ref, theta_ref, v_ref);

    const double theta0 = theta_ref[0] + av::math::normalize_angle(theta0_raw - theta_ref[0]);
    const std::array<double, 4> x_state = {x0, y0, theta0, v0};

    bool is_junction    = false;
    bool map_has_yellow = true;
    double map_rmin     = av::config::STANDARD_ROAD_MIN_M;
    double map_rmax     = av::config::STANDARD_ROAD_MAX_M;

    if (has_live_corridor) {
        is_junction    = (corridor.is_junction != 0);
        map_has_yellow = (corridor.map_is_yellow_solid != 0);
        map_rmin       = corridor.map_road_min;
        map_rmax       = corridor.map_road_max;
        m_impl->corridor_tracker.update_live_map_bounds(
            m_impl->current_idx, map_rmin, map_rmax, map_has_yellow, is_junction);
    } else {
        const auto fallback_c = m_impl->corridor_tracker.get_corridor_at_idx(m_impl->current_idx);
        map_rmin       = fallback_c.road_min;
        map_rmax       = fallback_c.road_max;
        map_has_yellow = fallback_c.is_yellow_solid;
        is_junction    = fallback_c.is_junction;
    }

    // 4. YellowLineDetector via detect_from_rgb_image(nullptr,...) to preserve EMA smoothing
    const auto lane_res = m_impl->yellow_detector.detect_from_rgb_image(
        nullptr, 0, 0,
        x0, y0, theta0_raw, x_ref[0], y_ref[0], theta_ref[0],
        map_has_yellow, m_impl->solver.is_roadblock(), is_junction, dt_loop,
        map_rmin, map_rmax);
    m_impl->solver.update_yellow_line_constraint(lane_res, dt_loop);

    auto corridor_data = m_impl->corridor_tracker.get_horizon_corridor(
        m_impl->current_idx, av::config::MPC_N);
    corridor_data.is_junction = is_junction;

    std::vector<av::perception::RawActorData> raw_actors;
    raw_actors.reserve(obstacles.size());
    for (const auto& obs : obstacles) {
        av::perception::RawActorData pkt{};
        pkt.id         = obs.id;
        pkt.x          = obs.x;
        pkt.y          = obs.y;
        pkt.z          = obs.z;
        pkt.yaw_rad    = obs.yaw_rad;
        pkt.extent_x   = obs.extent_x;
        pkt.extent_y   = obs.extent_y;
        pkt.vx         = obs.vx;
        pkt.vy         = obs.vy;
        pkt.is_vehicle = obs.is_vehicle;
        raw_actors.push_back(pkt);
    }

    const auto detected_obs = m_impl->obstacle_detector.process_scan(
        x0, y0, theta0_raw, raw_actors,
        m_impl->traj_x, m_impl->traj_y, m_impl->traj_theta, m_impl->traj_s,
        m_impl->current_idx, dt_loop);

    const auto safety_info = m_impl->safety_manager.update(
        x0, y0, theta0_raw, v0, detected_obs, dt_loop);

    double steer_cmd = 0.0;
    double accel_cmd = 0.0;
    double solve_ms = 0.0;
    bool solve_ok = true;
    bool bypass_rate_limit = false;

    if (safety_info.is_emergency) {
        // Mode 2 Emergency: preserve static obstacle chain in nominal guess
        m_impl->solver.reset_nominal(true);
        steer_cmd = 0.0;
        accel_cmd = av::config::MAX_BRAKING_MS2;
        bypass_rate_limit = true;
    } else {
        if (safety_info.mode_changed) {
            m_impl->solver.reset_nominal(true);
        }

        const auto t_solve_start = std::chrono::steady_clock::now();
        const auto mpc_res = m_impl->solver.solve(
            x_state, x_ref, y_ref, theta_ref, v_ref,
            detected_obs, corridor_data, dt_loop);
        const auto t_solve_end = std::chrono::steady_clock::now();

        solve_ms = std::chrono::duration<double, std::milli>(t_solve_end - t_solve_start).count();
        solve_ok = mpc_res.is_success;

        if (mpc_res.is_success) {
            steer_cmd = mpc_res.steer_rad;
            accel_cmd = mpc_res.acceleration_m_s2;
        } else {
            steer_cmd = 0.0;
            accel_cmd = -1.0;
        }

        if (m_impl->solver.is_roadblock_stopped()) {
            steer_cmd = 0.0;
            accel_cmd = std::min(accel_cmd, -0.74);
        }

        // Yellow Line Safety Shield (Mode 1 only)
        if (lane_res.line_type == av::types::LineType::SOLID && lane_res.d_yellow_line_m <= 1.05) {
            const double v_lat_ego = v0 * std::sin(theta0 - theta_ref[0]);
            if (m_impl->solver.is_roadblock() ||
                (lane_res.d_yellow_line_m <= 1.00 && v_lat_ego < -0.05 && v0 > 0.5)) {
                steer_cmd = std::max(0.05, steer_cmd);
                accel_cmd = av::config::MAX_BRAKING_MS2;
                bypass_rate_limit = true;
            } else if (v_lat_ego < -0.02) {
                const double push_right = std::clamp(0.02 + (1.05 - lane_res.d_yellow_line_m) * 0.25, 0.02, 0.06);
                steer_cmd = std::max(push_right, steer_cmd);
            }
        }
    }

    if (!bypass_rate_limit) {
        const double max_jerk = m_impl->solver.is_roadblock() ? 4.5 : 2.5;
        const double max_da = max_jerk * dt_loop;
        accel_cmd = std::clamp(accel_cmd, m_impl->prev_accel_cmd - max_da, m_impl->prev_accel_cmd + max_da);
    }

    const double steer_clamped = std::clamp(
        steer_cmd, -av::config::MAX_WHEEL_ANGLE_RAD, av::config::MAX_WHEEL_ANGLE_RAD);
    const double accel_clamped = std::clamp(
        accel_cmd, av::config::MAX_BRAKING_MS2, av::config::MAX_ACCELERATION_MS2);

    m_impl->prev_accel_cmd = accel_clamped;
    m_impl->last_valid_steer_rad = steer_clamped;

    cmd.steering_angle = static_cast<float>(steer_clamped);
    cmd.acceleration   = static_cast<float>(accel_clamped);

    publish_telemetry(
        solve_ms, solve_ok, detected_obs.size(), lane_res.d_yellow_line_m,
        safety_info.is_emergency, m_impl->solver.is_roadblock(), false);
    return cmd;
}

} // namespace mpc
