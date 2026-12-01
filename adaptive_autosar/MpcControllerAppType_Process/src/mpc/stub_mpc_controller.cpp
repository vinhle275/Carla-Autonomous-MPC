#include "mpc/stub_mpc_controller.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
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
    size_t current_idx{0};

    std::chrono::steady_clock::time_point last_cycle_clock{};
    bool has_prev_clock{false};
};

StubMpcController::StubMpcController()
    : m_impl(std::make_unique<Impl>())
{
}

StubMpcController::~StubMpcController() = default;

void StubMpcController::UpdateVehicleState(const TrajectoryPoint& state)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_currentState = state;
    m_hasState = true;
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

    TrajectoryList padded = trajectory;
    if (padded.size() == 1) {
        TrajectoryPoint p1 = padded.front();
        p1.x += 2.0 * std::cos(p1.yaw);
        p1.y += 2.0 * std::sin(p1.yaw);
        padded.push_back(p1);
    }

    const size_t n = padded.size();
    m_impl->traj_x.resize(n);
    m_impl->traj_y.resize(n);
    m_impl->traj_theta.resize(n);
    m_impl->traj_v.resize(n);
    m_impl->traj_s.assign(n, 0.0);

    for (size_t i = 0; i < n; ++i) {
        m_impl->traj_x[i]     = padded[i].x;
        m_impl->traj_y[i]     = padded[i].y;
        m_impl->traj_theta[i] = padded[i].yaw;
        m_impl->traj_v[i]     = padded[i].v_ref;
        if (i > 0) {
            m_impl->traj_s[i] = m_impl->traj_s[i - 1] +
                std::hypot(m_impl->traj_x[i] - m_impl->traj_x[i - 1],
                           m_impl->traj_y[i] - m_impl->traj_y[i - 1]);
        }
    }

    av::math::unwrap_angles(m_impl->traj_theta);
    m_impl->corridor_tracker.build_trajectory_corridor(
        m_impl->traj_x, m_impl->traj_y, m_impl->traj_theta, m_impl->traj_s);
    m_impl->corridor_tracker.load_opendrive_corridor_cache(
        "/workspace/mpc_upstream/configs/trajectories/opendrive_corridor_cache.csv");

    m_impl->solver.set_global_trajectory(
        m_impl->traj_x, m_impl->traj_y, m_impl->traj_theta, m_impl->traj_v);
    m_impl->solver.set_corridor_tracker(&m_impl->corridor_tracker);
    m_impl->obstacle_detector.clear_memory();
    m_impl->safety_manager.reset();
    m_impl->yellow_detector.reset_hold();
    m_impl->current_idx = 0;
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

VehicleControlCmd StubMpcController::ComputeControlCommand()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    ++m_stepCounter;

    VehicleControlCmd cmd{};
    cmd.steering_angle = 0.0f;
    cmd.acceleration   = 0.0f;

    if (!m_hasState || !m_hasTrajectory || m_impl->traj_x.size() < 2) {
        m_lastSolveTimeMs = 0.0;
        m_lastSolveSuccess = false;
        return cmd;
    }

    const auto t_now = std::chrono::steady_clock::now();
    double dt_loop = 0.05;
    if (m_impl->has_prev_clock) {
        dt_loop = std::chrono::duration<double>(t_now - m_impl->last_cycle_clock).count();
        dt_loop = std::clamp(dt_loop, 0.02, 0.15);
    }
    m_impl->last_cycle_clock = t_now;
    m_impl->has_prev_clock = true;

    const double x0         = m_currentState.x;
    const double y0         = m_currentState.y;
    const double theta0_raw = m_currentState.yaw;
    const double v0         = m_currentState.v_ref;

    if (m_impl->current_idx < m_impl->traj_x.size()) {
        const double dist_to_hint = std::hypot(
            x0 - m_impl->traj_x[m_impl->current_idx],
            y0 - m_impl->traj_y[m_impl->current_idx]);
        if (dist_to_hint > 10.0) {
            m_impl->current_idx = 0;
            m_impl->solver.reset_nominal();
            m_impl->obstacle_detector.clear_memory();
            m_impl->safety_manager.reset();
        }
    }

    const auto proj = av::math::project_to_frenet(
        x0, y0,
        m_impl->traj_x, m_impl->traj_y, m_impl->traj_theta, m_impl->traj_s,
        m_impl->current_idx);
    m_impl->current_idx = proj.closest_idx;

    if (m_impl->current_idx >= m_impl->traj_x.size() - 2) {
        m_lastSolveTimeMs = 0.0;
        m_lastSolveSuccess = true;
        cmd.steering_angle = 0.0f;
        cmd.acceleration   = static_cast<float>(av::config::MAX_BRAKING_MS2);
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

    if (m_hasLiveCorridor) {
        is_junction    = (m_latestCorridor.is_junction != 0);
        map_has_yellow = (m_latestCorridor.map_is_yellow_solid != 0);
        map_rmin       = m_latestCorridor.map_road_min;
        map_rmax       = m_latestCorridor.map_road_max;
        m_impl->corridor_tracker.update_live_map_bounds(
            m_impl->current_idx, map_rmin, map_rmax, map_has_yellow, is_junction);
    } else {
        const auto fallback_c = m_impl->corridor_tracker.get_corridor_at_idx(m_impl->current_idx);
        map_rmin       = fallback_c.road_min;
        map_rmax       = fallback_c.road_max;
        map_has_yellow = fallback_c.is_yellow_solid;
        is_junction    = fallback_c.is_junction;
    }

    const auto lane_res = m_impl->yellow_detector.detect_from_features(
        x0, y0, theta0_raw, x_ref[0], y_ref[0], theta_ref[0],
        map_has_yellow, m_impl->solver.is_roadblock(), is_junction, dt_loop,
        map_rmin, map_rmax);
    m_impl->solver.update_yellow_line_constraint(lane_res, dt_loop);
    m_lastYellowDistanceM = lane_res.d_yellow_line_m;

    auto corridor_data = m_impl->corridor_tracker.get_horizon_corridor(
        m_impl->current_idx, av::config::MPC_N);
    corridor_data.is_junction = is_junction;

    std::vector<av::perception::RawActorData> raw_actors;
    raw_actors.reserve(m_latestObstacles.size());
    for (const auto& obs : m_latestObstacles) {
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
    m_lastObstacleCount = detected_obs.size();

    const auto safety_info = m_impl->safety_manager.update(
        x0, y0, theta0_raw, v0, detected_obs, dt_loop);
    m_lastEmergency = safety_info.is_emergency;

    double steer_cmd = 0.0;
    double accel_cmd = 0.0;

    if (safety_info.is_emergency) {
        m_impl->solver.reset_nominal();
        m_lastSolveTimeMs = 0.0;
        m_lastSolveSuccess = true;
        steer_cmd = 0.0;
        accel_cmd = av::config::MAX_BRAKING_MS2;
    } else {
        if (safety_info.mode_changed) {
            m_impl->solver.reset_nominal();
        }

        const auto t_solve_start = std::chrono::steady_clock::now();
        const auto mpc_res = m_impl->solver.solve(
            x_state, x_ref, y_ref, theta_ref, v_ref,
            detected_obs, corridor_data, dt_loop);
        const auto t_solve_end = std::chrono::steady_clock::now();

        m_lastSolveTimeMs = std::chrono::duration<double, std::milli>(t_solve_end - t_solve_start).count();
        m_lastSolveSuccess = mpc_res.is_success;

        if (mpc_res.is_success) {
            steer_cmd = mpc_res.steer_rad;
            accel_cmd = mpc_res.acceleration_m_s2;
        } else {
            steer_cmd = 0.0;
            accel_cmd = -1.0;
        }

        if (m_impl->solver.is_roadblock_stopped()) {
            steer_cmd = 0.0;
            accel_cmd = std::min(accel_cmd, -1.2);
        }

        if (lane_res.line_type == av::types::LineType::SOLID && lane_res.d_yellow_line_m <= 1.05) {
            const double v_lat_ego = v0 * std::sin(theta0 - theta_ref[0]);
            if (m_impl->solver.is_roadblock() ||
                (lane_res.d_yellow_line_m <= 1.00 && v_lat_ego < -0.05 && v0 > 0.5)) {
                steer_cmd = std::max(0.05, steer_cmd);
                accel_cmd = av::config::MAX_BRAKING_MS2;
            } else if (v_lat_ego < -0.02) {
                const double push_right = std::clamp(0.02 + (1.05 - lane_res.d_yellow_line_m) * 0.25, 0.02, 0.06);
                steer_cmd = std::max(push_right, steer_cmd);
            }
        }
    }

    m_lastRoadblock = m_impl->solver.is_roadblock();

    const double steer_clamped = std::clamp(
        steer_cmd, -av::config::MAX_WHEEL_ANGLE_RAD, av::config::MAX_WHEEL_ANGLE_RAD);
    const double accel_clamped = std::clamp(
        accel_cmd, av::config::MAX_BRAKING_MS2, av::config::MAX_ACCELERATION_MS2);

    cmd.steering_angle = static_cast<float>(steer_clamped);
    cmd.acceleration   = static_cast<float>(accel_clamped);
    return cmd;
}

} // namespace mpc
