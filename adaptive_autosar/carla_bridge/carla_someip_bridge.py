#!/usr/bin/env python3
import argparse
import csv
import math
import os
import socket
import struct
import threading
import time
import carla

HOST_IP = "192.168.65.6"
SD_MCAST_IP = "224.244.224.245"
SD_PORT = 30490
RPI_MOTION_PORT = 31000
RPI_PERCEPTION_PORT = 31001
CARLA_PORT = 33000

MAX_WHEEL_ANGLE_RAD = 70.0 * math.pi / 180.0
MAX_ACCELERATION_MS2 = 10.0
MAX_BRAKING_MS2 = -4.1
DEFAULT_ROAD_HALF_WIDTH_M = 1.75
R_CLEARANCE = 1.30


class SmoothActuator:
    def __init__(self):
        self.prev_thr = 0.0
        self.prev_brk = 0.0
        self.prev_steer = 0.0

    def step(self, wheel_angle_rad: float, accel_ms2: float, speed_ms: float, dt: float = 0.05):
        if speed_ms < 0.8:
            accel_ms2 = min(accel_ms2, 2.2)

        if accel_ms2 <= 0.0:
            raw_thr = 0.0
            is_turning = abs(wheel_angle_rad) > 0.08
            if is_turning and speed_ms > 0.8 and accel_ms2 >= -0.35:
                raw_brk = 0.0
            elif is_turning and speed_ms > 0.8 and accel_ms2 >= -1.8:
                b = (abs(accel_ms2) - 0.35) / (abs(MAX_BRAKING_MS2) * 2.2)
                raw_brk = min(b, 0.12)
            elif speed_ms < 2.5 and accel_ms2 >= -1.2:
                raw_brk = min(abs(accel_ms2 / MAX_BRAKING_MS2), 0.18)
            else:
                raw_brk = min(abs(accel_ms2 / MAX_BRAKING_MS2), 1.0)
        else:
            raw_thr = min(accel_ms2 / MAX_ACCELERATION_MS2, 1.0)
            raw_brk = 0.0

        raw_steer = max(-1.0, min(1.0, wheel_angle_rad / MAX_WHEEL_ANGLE_RAD))

        max_d_thr = 2.8 * dt
        max_d_brk = 4.5 * dt
        max_d_str = 3.2 * dt

        thr = self.prev_thr + max(-max_d_thr, min(max_d_thr, raw_thr - self.prev_thr))
        brk = self.prev_brk + max(-max_d_brk, min(max_d_brk, raw_brk - self.prev_brk))
        steer = self.prev_steer + max(-max_d_str, min(max_d_str, raw_steer - self.prev_steer))

        if thr > 0.01:
            brk = 0.0
        self.prev_thr, self.prev_brk, self.prev_steer = thr, brk, steer
        return float(thr), float(brk), float(steer)


def load_csv_rows(csv_path: str):
    if not csv_path or not os.path.exists(csv_path):
        return []
    with open(csv_path, "r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def load_trajectory_csv(csv_path: str):
    waypoints = []
    for row in load_csv_rows(csv_path):
        waypoints.append((
            float(row["x"]),
            float(row["y"]),
            float(row["theta_rad"]),
            float(row["v_m_s"]),
        ))
    return waypoints


def someip_header(svc_id, method_id, payload_len, client_id=0x0000, session_id=1, msg_type=0x02):
    return struct.pack(
        ">HHIHHBBBB",
        svc_id, method_id, 8 + payload_len,
        client_id, session_id, 0x01, 0x01, msg_type, 0x00
    )


def ipv4_endpoint_opt(ip, port):
    return struct.pack(">HBB4sBBH", 0x0009, 0x04, 0x00, socket.inet_aton(ip), 0x00, 0x11, port)


def build_offer_4096(sess):
    flags = 0xC0 if sess == 1 else 0x40
    entry = struct.pack(">BBBBHHB3sI", 0x01, 0x00, 0x00, 0x10, 4096, 1, 1, b"\x00\x00\x05", 0)
    opt = ipv4_endpoint_opt(HOST_IP, CARLA_PORT)
    sd_body = struct.pack(">B3sI", flags, b"\x00\x00\x00", len(entry)) + entry + struct.pack(">I", len(opt)) + opt
    return someip_header(0xFFFF, 0x8100, len(sd_body), session_id=sess) + sd_body


def build_offer_4098(sess):
    flags = 0xC0 if sess == 1 else 0x40
    entry = struct.pack(">BBBBHHB3sI", 0x01, 0x00, 0x00, 0x10, 4098, 1, 1, b"\x00\x00\x05", 0)
    opt = ipv4_endpoint_opt(HOST_IP, CARLA_PORT)
    sd_body = struct.pack(">B3sI", flags, b"\x00\x00\x00", len(entry)) + entry + struct.pack(">I", len(opt)) + opt
    return someip_header(0xFFFF, 0x8100, len(sd_body), session_id=sess) + sd_body


def build_subscribe_4097(sess):
    entry = struct.pack(">BBBBHHB3sBBH", 0x06, 0x00, 0x00, 0x10, 4097, 1, 1, b"\x00\x00\x05", 0x00, 0x00, 1)
    opt = ipv4_endpoint_opt(HOST_IP, CARLA_PORT)
    sd_body = struct.pack(">B3sI", 0x40, b"\x00\x00\x00", len(entry)) + entry + struct.pack(">I", len(opt)) + opt
    return someip_header(0xFFFF, 0x8100, len(sd_body), session_id=sess) + sd_body


def build_subscribe_ack(svc_id, cid, sid, ttl_bytes, eg_id, counter):
    entry = struct.pack(">BBBBHHB3sBBH", 0x07, 0x00, 0x00, 0x00, svc_id, 1, 1, ttl_bytes, 0x00, counter, eg_id)
    sd_body = struct.pack(">B3sI", 0x40, b"\x00\x00\x00", len(entry)) + entry + struct.pack(">I", 0)
    return someip_header(0xFFFF, 0x8100, len(sd_body), client_id=cid, session_id=sid) + sd_body


class CarlaSomeIpBridge:
    def __init__(self, carla_host: str, carla_port: int, traj_path: str,
                 obs_path: str, moving_obs_path: str, with_obstacles: bool, town: str):
        self.waypoints = load_trajectory_csv(traj_path)[::2]
        if len(self.waypoints) < 2:
            raise RuntimeError(f"Qu? ??o kh?ng h?p l? t?i {traj_path}")

        self.obs_path = obs_path
        self.moving_obs_path = moving_obs_path
        self.with_obstacles = with_obstacles

        print(f"[CARLA-Bridge] ?ang k?t n?i t?i CARLA Simulator t?i {carla_host}:{carla_port}...")
        self.client = carla.Client(carla_host, carla_port)
        self.client.set_timeout(15.0)
        self.world = self.client.load_world(town) if town else self.client.get_world()
        self.carla_map = self.world.get_map()

        self.original_settings = self.world.get_settings()
        settings = self.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 0.05
        self.world.apply_settings(settings)
        self.world.tick()

        self.ego_vehicle = None
        self.spawned_actors = []
        self.actor_metadata = {}
        self.moving_obstacle_entries = []
        self.corridor_table = []
        self.current_wp_idx = 0

        self.spectator = self.world.get_spectator()
        self.cam_pos = None
        self.cam_yaw = None

        self._precompute_opendrive_corridor()
        self._setup_ego_and_obstacles()

        self.data_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.data_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.data_sock.bind((HOST_IP, CARLA_PORT))
        self.data_sock.settimeout(0.1)

        self.sd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self.sd_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sd_sock.bind(("0.0.0.0", SD_PORT))
        mreq = struct.pack("4s4s", socket.inet_aton(SD_MCAST_IP), socket.inet_aton(HOST_IP))
        self.sd_sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        self.sd_sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(HOST_IP))
        self.sd_sock.settimeout(0.1)

        self.cmd_lock = threading.Lock()
        self.latest_steer_rad = 0.0
        self.latest_accel_ms2 = 0.0
        self.has_cmd = False
        self.actuator = SmoothActuator()
        self.running = True

        self.traj_win_start = 0
        self.traj_win_len = 2000

    def _compute_waypoint_corridor(self, x: float, y: float, theta_rad: float):
        default_min = -DEFAULT_ROAD_HALF_WIDTH_M + R_CLEARANCE
        default_max = DEFAULT_ROAD_HALF_WIDTH_M - R_CLEARANCE
        if self.carla_map is None:
            return default_min, default_max, True

        try:
            loc = carla.Location(x=float(x), y=float(y), z=0.5)
            wp = self.carla_map.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Driving)
            if wp is None:
                return default_min, default_max, True

            nx = -math.sin(theta_rad)
            ny = math.cos(theta_rad)
            dx = wp.transform.location.x - x
            dy = wp.transform.location.y - y
            d_center = nx * dx + ny * dy
            if abs(d_center) <= 0.40:
                d_center = 0.0

            curr_half_w = float(wp.lane_width / 2.0)

            d_right_legal = d_center + curr_half_w
            curr_r = wp
            has_r_solid = False
            found_r_lane = False
            while True:
                rm = curr_r.right_lane_marking
                is_r_solid = rm and rm.type in (
                    carla.LaneMarkingType.Solid,
                    carla.LaneMarkingType.SolidSolid,
                    carla.LaneMarkingType.SolidBroken
                )
                if is_r_solid:
                    has_r_solid = True
                    break
                next_r = curr_r.get_right_lane()
                if (next_r is not None and
                        next_r.lane_type == carla.LaneType.Driving and
                        (next_r.lane_id * wp.lane_id > 0)):
                    d_right_legal += float(next_r.lane_width)
                    curr_r = next_r
                    found_r_lane = True
                else:
                    break

            d_left_legal = d_center - curr_half_w
            is_yellow_solid = False
            has_l_solid = False
            found_l_lane = False
            curr_l = wp
            while True:
                lm = curr_l.left_lane_marking
                is_l_yellow = bool(lm and (lm.color == carla.LaneMarkingColor.Yellow))
                is_l_solid = bool(lm and lm.type in (
                    carla.LaneMarkingType.Solid,
                    carla.LaneMarkingType.SolidSolid,
                    carla.LaneMarkingType.SolidBroken
                ))
                is_l_broken = bool(lm and lm.type in (
                    carla.LaneMarkingType.Broken,
                    carla.LaneMarkingType.BrokenSolid,
                    carla.LaneMarkingType.BrokenBroken
                ))

                next_l = curr_l.get_left_lane()
                if next_l is not None and next_l.lane_type == carla.LaneType.Driving:
                    if next_l.lane_id * wp.lane_id > 0:
                        d_left_legal -= float(next_l.lane_width)
                        curr_l = next_l
                        found_l_lane = True
                    else:
                        if is_l_yellow and is_l_solid:
                            is_yellow_solid = True
                            has_l_solid = True
                            break
                        elif is_l_broken:
                            d_left_legal -= float(next_l.lane_width)
                            found_l_lane = True
                            break
                        else:
                            if is_l_solid:
                                is_yellow_solid = is_l_yellow
                                has_l_solid = True
                            break
                else:
                    if is_l_yellow and is_l_solid:
                        is_yellow_solid = True
                        has_l_solid = True
                    elif is_l_solid:
                        has_l_solid = True
                    break

            if getattr(wp, "is_junction", False):
                if not is_yellow_solid and not has_l_solid and not found_l_lane:
                    d_left_legal = min(d_left_legal, -5.25)
                if not has_r_solid and not found_r_lane:
                    d_right_legal = max(d_right_legal, 4.50)

            road_min = min(d_left_legal + R_CLEARANCE, -0.45)
            road_max = max(d_right_legal - R_CLEARANCE, 0.45)
            if road_min > road_max - 0.5:
                road_min = road_max - 0.5

            return float(road_min), float(road_max), bool(is_yellow_solid)
        except Exception:
            return default_min, default_max, True

    def _precompute_opendrive_corridor(self):
        n = len(self.waypoints)
        raw = [self._compute_waypoint_corridor(wx, wy, wth) for wx, wy, wth, _ in self.waypoints]
        rmin_list = [r[0] for r in raw]
        rmax_list = [r[1] for r in raw]
        yl_list   = [r[2] for r in raw]

        self.corridor_table = []
        self.junction_table = []
        for i in range(n):
            lo = max(0, i - 2)
            hi = min(n, i + 3)
            sm_min = sum(rmin_list[lo:hi]) / (hi - lo)
            sm_max = sum(rmax_list[lo:hi]) / (hi - lo)
            self.corridor_table.append((sm_min, sm_max, 1 if yl_list[i] else 0))
            wx_j, wy_j, _, _ = self.waypoints[i]
            wp_j = self.carla_map.get_waypoint(
                carla.Location(x=float(wx_j), y=float(wy_j), z=0.5),
                project_to_road=True, lane_type=carla.LaneType.Driving
            )
            self.junction_table.append(1 if (wp_j is not None and getattr(wp_j, "is_junction", False)) else 0)

        try:
            cache_path = "/workspace/mpc_upstream/configs/trajectories/opendrive_corridor_cache.csv"
            with open(cache_path, "w", encoding="utf-8", newline="") as fc:
                fc.write("road_min,road_max,is_yellow_solid\n")
                for rmin_v, rmax_v, yl_v in self.corridor_table:
                    fc.write(f"{rmin_v:.4f},{rmax_v:.4f},{yl_v}\n")
        except Exception as e:
            print(f"[CARLA-Bridge] C?nh b?o ghi opendrive_corridor_cache.csv: {e}")
        with open("/workspace/mpc_upstream/configs/trajectories/opendrive_corridor_cache.csv", "w", encoding="utf-8", newline="") as fc:
            fc.write("road_min,road_max,is_yellow_solid\n")
            for rmin_v, rmax_v, yl_v in self.corridor_table:
                fc.write(f"{rmin_v:.4f},{rmax_v:.4f},{yl_v}\n")
        print(f"[CARLA-Bridge] ?? tr?ch xu?t h?nh lang OpenDRIVE cho {n} waypoints.")

    def _query_live_corridor(self, ego_x: float, ego_y: float):
        is_junction = 0

        n = len(self.waypoints)
        if n == 0:
            return -0.45, 3.90, 1, is_junction

        lo = max(0, self.current_wp_idx - 30)
        hi = min(n, self.current_wp_idx + 120)
        best_idx = lo
        best_d2 = float("inf")
        for i in range(lo, hi):
            wx, wy, _, _ = self.waypoints[i]
            d2 = (wx - ego_x) ** 2 + (wy - ego_y) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_idx = i

        if best_d2 > 100.0:
            for i, (wx, wy, _, _) in enumerate(self.waypoints):
                d2 = (wx - ego_x) ** 2 + (wy - ego_y) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best_idx = i

        self.current_wp_idx = best_idx
        rmin, rmax, yl_int = self.corridor_table[best_idx]
        is_junction = self.junction_table[best_idx] if best_idx < len(self.junction_table) else 0
        return float(rmin), float(rmax), int(yl_int), int(is_junction)

    def _setup_ego_and_obstacles(self):
        for v in self.world.get_actors().filter("*vehicle*"):
            if v.is_alive:
                v.destroy()
        self.world.tick()

        bp_lib = self.world.get_blueprint_library()
        x0, y0, th0, _ = self.waypoints[0]
        wp = self.carla_map.get_waypoint(
            carla.Location(x=x0, y=y0, z=0.0), project_to_road=True, lane_type=carla.LaneType.Any
        )
        z0 = (wp.transform.location.z + 0.4) if wp else 0.5
        yaw_deg = math.degrees(th0)

        ego_bp = bp_lib.filter("vehicle.tesla.model3")[0]
        tf = carla.Transform(carla.Location(x=x0, y=y0, z=z0), carla.Rotation(yaw=yaw_deg))
        self.ego_vehicle = self.world.spawn_actor(ego_bp, tf)
        self.ego_vehicle.set_autopilot(False)
        self.spawned_actors.append(self.ego_vehicle)

        static_count = 0
        if self.with_obstacles:
            obs_bp = bp_lib.filter("vehicle.toyota.prius")[0]
            for ob in load_csv_rows(self.obs_path):
                ox, oy = float(ob["x"]), float(ob["y"])
                best_i = min(
                    range(len(self.waypoints)),
                    key=lambda i: (self.waypoints[i][0] - ox) ** 2 + (self.waypoints[i][1] - oy) ** 2
                )
                oyaw = math.degrees(self.waypoints[best_i][2])
                owp = self.carla_map.get_waypoint(
                    carla.Location(x=ox, y=oy, z=0.0), project_to_road=True, lane_type=carla.LaneType.Any
                )
                oz = (owp.transform.location.z + 0.35) if owp else 0.5
                otf = carla.Transform(carla.Location(x=ox, y=oy, z=oz), carla.Rotation(yaw=oyaw))
                act = self.world.try_spawn_actor(obs_bp, otf)
                if act is not None:
                    act.apply_control(carla.VehicleControl(hand_brake=True, throttle=0.0, brake=1.0))
                    self.spawned_actors.append(act)
                    bb = act.bounding_box.extent
                    self.actor_metadata[act.id] = {
                        "static": True,
                        "x": float(ox),
                        "y": float(oy),
                        "z": float(oz),
                        "yaw_rad": math.radians(oyaw),
                        "extent_x": max(float(bb.x), 0.4),
                        "extent_y": max(float(bb.y), 0.4),
                        "is_vehicle": 1,
                        "vx": 0.0,
                        "vy": 0.0,
                    }
                    static_count += 1

        moving_count = 0
        if self.with_obstacles:
            m_bp = bp_lib.filter("vehicle.toyota.prius")[0]
            groups = {}
            for row in load_csv_rows(self.moving_obs_path):
                groups.setdefault(int(row["obstacle_id"]), []).append(row)

            for _, wps in groups.items():
                wps.sort(key=lambda r: int(r["wp_index"]))
                if len(wps) < 2:
                    continue
                path_xy = [(float(w["x"]), float(w["y"])) for w in wps]
                mwp = self.carla_map.get_waypoint(
                    carla.Location(x=path_xy[0][0], y=path_xy[0][1], z=0.0),
                    project_to_road=True, lane_type=carla.LaneType.Any
                )
                mz = (mwp.transform.location.z + 0.4) if mwp else 0.5
                init_yaw = math.degrees(math.atan2(path_xy[1][1] - path_xy[0][1], path_xy[1][0] - path_xy[0][0]))
                mtf = carla.Transform(carla.Location(x=path_xy[0][0], y=path_xy[0][1], z=mz), carla.Rotation(yaw=init_yaw))
                m_act = self.world.try_spawn_actor(m_bp, mtf)
                if m_act is not None:
                    try:
                        m_act.set_autopilot(False)
                        m_act.set_simulate_physics(False)
                    except Exception:
                        pass
                    self.spawned_actors.append(m_act)
                    bb = m_act.bounding_box.extent
                    self.actor_metadata[m_act.id] = {
                        "extent_x": max(float(bb.x), 0.4),
                        "extent_y": max(float(bb.y), 0.4),
                        "is_vehicle": 1,
                        "vx": 0.0,
                        "vy": 0.0,
                    }
                    s_accum = [0.0]
                    for k in range(1, len(path_xy)):
                        s_accum.append(s_accum[-1] + math.hypot(
                            path_xy[k][0] - path_xy[k - 1][0], path_xy[k][1] - path_xy[k - 1][1]
                        ))
                    self.moving_obstacle_entries.append({
                        "actor": m_act,
                        "path_xy": path_xy,
                        "s_accum": s_accum,
                        "total_s": s_accum[-1],
                        "current_s": 0.0,
                        "speed_ms": float(wps[0].get("speed_ms", 9.0)),
                        "road_z": mz,
                        "finished": False,
                    })
                    moving_count += 1

        self.world.tick()
        print(f"[CARLA-Bridge] ?? t?o Ego + {static_count} v?t c?n t?nh + {moving_count} v?t c?n di ??ng.")

        debug = self.world.debug
        for i in range(0, len(self.waypoints), 2):
            wx, wy, _, _ = self.waypoints[i]
            wwp = self.carla_map.get_waypoint(
                carla.Location(x=wx, y=wy, z=0.0), project_to_road=True, lane_type=carla.LaneType.Any
            )
            wz = (wwp.transform.location.z + 0.25) if wwp else z0
            debug.draw_point(carla.Location(x=wx, y=wy, z=wz), size=0.08, color=carla.Color(0, 255, 0), life_time=300.0)

    def _step_moving_obstacles(self, dt: float):
        for entry in self.moving_obstacle_entries:
            act = entry["actor"]
            if act is None or not act.is_alive or entry["finished"]:
                continue
            entry["current_s"] += entry["speed_ms"] * dt
            if entry["current_s"] >= entry["total_s"]:
                entry["current_s"] = entry["total_s"]
                entry["finished"] = True
                self.actor_metadata[act.id]["vx"] = 0.0
                self.actor_metadata[act.id]["vy"] = 0.0
                continue

            s_q = entry["current_s"]
            s_acc = entry["s_accum"]
            pts = entry["path_xy"]
            seg = 0
            while seg + 1 < len(s_acc) - 1 and s_acc[seg + 1] < s_q:
                seg += 1
            ds = max(s_acc[seg + 1] - s_acc[seg], 1e-6)
            alpha = (s_q - s_acc[seg]) / ds
            nx = pts[seg][0] + alpha * (pts[seg + 1][0] - pts[seg][0])
            ny = pts[seg][1] + alpha * (pts[seg + 1][1] - pts[seg][1])
            yaw_rad = math.atan2(pts[seg + 1][1] - pts[seg][1], pts[seg + 1][0] - pts[seg][0])
            act.set_transform(carla.Transform(
                carla.Location(x=nx, y=ny, z=entry["road_z"]),
                carla.Rotation(yaw=math.degrees(yaw_rad))
            ))
            self.actor_metadata[act.id]["vx"] = entry["speed_ms"] * math.cos(yaw_rad)
            self.actor_metadata[act.id]["vy"] = entry["speed_ms"] * math.sin(yaw_rad)

    def _update_smooth_camera(self, tf, yaw_rad: float):
        if self.spectator is None:
            return
        target_x = tf.location.x - 7.5 * math.cos(yaw_rad)
        target_y = tf.location.y - 7.5 * math.sin(yaw_rad)
        target_z = tf.location.z + 3.4
        target_yaw = tf.rotation.yaw

        if self.cam_pos is None:
            self.cam_pos = [target_x, target_y, target_z]
            self.cam_yaw = target_yaw
        else:
            alpha = 0.28
            self.cam_pos[0] += alpha * (target_x - self.cam_pos[0])
            self.cam_pos[1] += alpha * (target_y - self.cam_pos[1])
            self.cam_pos[2] += alpha * (target_z - self.cam_pos[2])
            dyaw = (target_yaw - self.cam_yaw + 180.0) % 360.0 - 180.0
            self.cam_yaw += alpha * dyaw

        self.spectator.set_transform(carla.Transform(
            carla.Location(x=self.cam_pos[0], y=self.cam_pos[1], z=self.cam_pos[2]),
            carla.Rotation(pitch=-15.0, yaw=self.cam_yaw, roll=0.0)
        ))

    def _handle_sd_packet(self, pkt, addr):
        if len(pkt) < 16:
            return
        svc_id, evt_id, _, cid, sid, _, _, _, _ = struct.unpack(">HHIHHBBBB", pkt[:16])
        payload = pkt[16:]
        if svc_id == 0xFFFF and evt_id == 0x8100 and len(payload) >= 24:
            entries_len = struct.unpack(">I", payload[4:8])[0]
            offset = 8
            while offset + 16 <= 8 + entries_len:
                etype, _, _, _, esvc, _, _, ttl_b, _, cnt, eg_id = struct.unpack(
                    ">BBBBHHB3sBBH", payload[offset:offset + 16]
                )
                if etype == 0x06 and esvc in (4096, 4098):
                    ack = build_subscribe_ack(esvc, cid, sid, ttl_b, eg_id, cnt)
                    self.sd_sock.sendto(ack, addr)
                offset += 16

    def _listen_sd(self):
        while self.running:
            try:
                pkt, addr = self.sd_sock.recvfrom(4096)
                self._handle_sd_packet(pkt, addr)
            except socket.timeout:
                continue

    def _listen_data(self):
        while self.running:
            try:
                pkt, addr = self.data_sock.recvfrom(4096)
                if len(pkt) < 16:
                    continue
                svc_id, evt_id, _, _, _, _, _, _, _ = struct.unpack(">HHIHHBBBB", pkt[:16])
                payload = pkt[16:]
                if svc_id == 0xFFFF and evt_id == 0x8100:
                    self._handle_sd_packet(pkt, addr)
                elif svc_id == 4097 and evt_id == 0x8001 and len(payload) >= 8:
                    steer_rad, accel_ms2 = struct.unpack(">ff", payload[:8])
                    with self.cmd_lock:
                        self.latest_steer_rad = steer_rad
                        self.latest_accel_ms2 = accel_ms2
                        self.has_cmd = True
            except socket.timeout:
                continue

    def run(self):
        threading.Thread(target=self._listen_sd, daemon=True).start()
        threading.Thread(target=self._listen_data, daemon=True).start()
        print("[CARLA-Bridge] ?ang ch?y ??ng b? 20 Hz (Motion 4096 + Control 4097 + Perception 4098)...")

        sd_session = 1
        data_session = 1
        tick = 0
        active_step = 0
        prev_accel = 0.0
        telem_path = "/workspace/para_simulation_telemetry.csv"
        telem_file = open(telem_path, "w", encoding="utf-8", newline="")
        telem_writer = csv.writer(telem_file)
        telem_writer.writerow([
            "step", "time_s", "x", "y", "yaw_rad", "v_ego", "v_ref",
            "lat_err", "head_err", "steer", "throttle", "brake",
            "accel", "jerk", "obs_count", "road_min", "road_max"
        ])

        try:
            while self.running:
                t0 = time.monotonic()

                if tick % 20 == 0:
                    for builder in (build_offer_4096, build_offer_4098, build_subscribe_4097):
                        self.sd_sock.sendto(builder(sd_session), (SD_MCAST_IP, SD_PORT))
                        sd_session = (sd_session % 65535) + 1

                if tick % 100 == 0:
                    sub_wps = self.waypoints[self.traj_win_start:self.traj_win_start + self.traj_win_len]
                    traj_body = b"".join(struct.pack(">dddd", *wp) for wp in sub_wps)
                    traj_payload = struct.pack(">I", len(traj_body)) + traj_body
                    pkt_traj = someip_header(
                        4096, 0x8002, len(traj_payload), client_id=0xA001, session_id=data_session
                    ) + traj_payload
                    self.data_sock.sendto(pkt_traj, (HOST_IP, RPI_MOTION_PORT))
                    data_session = (data_session % 65535) + 1

                self._step_moving_obstacles(0.05)

                tf = self.ego_vehicle.get_transform()
                vel = self.ego_vehicle.get_velocity()
                x = float(tf.location.x)
                y = float(tf.location.y)
                yaw = math.radians(float(tf.rotation.yaw))
                v = math.hypot(float(vel.x), float(vel.y))

                state_payload = struct.pack(">dddd", x, y, yaw, v)
                pkt_state = someip_header(
                    4096, 0x8001, len(state_payload), client_id=0xA001, session_id=data_session
                ) + state_payload
                self.data_sock.sendto(pkt_state, (HOST_IP, RPI_MOTION_PORT))
                data_session = (data_session % 65535) + 1

                rmin, rmax, yl_int, is_junc = self._query_live_corridor(x, y)
                cor_payload = struct.pack(">ddBB", rmin, rmax, yl_int, is_junc)
                pkt_cor = someip_header(
                    4098, 0x8002, len(cor_payload), client_id=0xA002, session_id=data_session
                ) + cor_payload
                self.data_sock.sendto(pkt_cor, (HOST_IP, RPI_PERCEPTION_PORT))
                data_session = (data_session % 65535) + 1

                obs_chunks = []
                for act in self.spawned_actors:
                    if act.id == self.ego_vehicle.id:
                        continue
                    meta = self.actor_metadata.get(act.id, {})
                    if meta.get("static", False):
                        ax, ay, az, ayaw = meta["x"], meta["y"], meta["z"], meta["yaw_rad"]
                        vx_a, vy_a = 0.0, 0.0
                    else:
                        if not act.is_alive:
                            continue
                        atf = act.get_transform()
                        ax, ay, az = float(atf.location.x), float(atf.location.y), float(atf.location.z)
                        ayaw = math.radians(float(atf.rotation.yaw))
                        vx_a = float(meta.get("vx", 0.0))
                        vy_a = float(meta.get("vy", 0.0))
                    if math.hypot(ax - x, ay - y) < 38.0:
                        obs_chunks.append(struct.pack(
                            ">iddddddddB",
                            int(act.id),
                            ax, ay, az, ayaw,
                            float(meta.get("extent_x", 2.4)),
                            float(meta.get("extent_y", 1.0)),
                            vx_a, vy_a,
                            int(meta.get("is_vehicle", 1)),
                        ))
                obs_body = b"".join(obs_chunks)
                obs_payload = struct.pack(">I", len(obs_body)) + obs_body
                pkt_obs = someip_header(
                    4098, 0x8001, len(obs_payload), client_id=0xA002, session_id=data_session
                ) + obs_payload
                self.data_sock.sendto(pkt_obs, (HOST_IP, RPI_PERCEPTION_PORT))
                data_session = (data_session % 65535) + 1

                with self.cmd_lock:
                    steer_rad = self.latest_steer_rad
                    accel_ms2 = self.latest_accel_ms2
                    ready = self.has_cmd

                thr, brk = 0.0, 0.0
                if ready:
                    thr, brk, steer_norm = self.actuator.step(steer_rad, accel_ms2, v, 0.05)
                    self.ego_vehicle.apply_control(carla.VehicleControl(throttle=thr, brake=brk, steer=steer_norm))

                self._update_smooth_camera(tf, yaw)
                self.world.tick()

                if ready and self.waypoints:
                    wx, wy, wth, wv = self.waypoints[self.current_wp_idx]
                    nx = -math.sin(wth)
                    ny = math.cos(wth)
                    lat_err = (x - wx) * nx + (y - wy) * ny
                    head_err = (yaw - wth + math.pi) % (2.0 * math.pi) - math.pi
                    jerk = (accel_ms2 - prev_accel) / 0.05
                    prev_accel = accel_ms2
                    telem_writer.writerow([
                        active_step,
                        f"{active_step * 0.05:.4f}",
                        f"{x:.4f}",
                        f"{y:.4f}",
                        f"{yaw:.4f}",
                        f"{v:.4f}",
                        f"{wv:.4f}",
                        f"{lat_err:.4f}",
                        f"{head_err:.4f}",
                        f"{steer_rad:.4f}",
                        f"{thr:.4f}",
                        f"{brk:.4f}",
                        f"{accel_ms2:.4f}",
                        f"{jerk:.4f}",
                        len(obs_chunks),
                        f"{rmin:.4f}",
                        f"{rmax:.4f}",
                    ])
                    if active_step % 20 == 0:
                        telem_file.flush()
                    active_step += 1

                if tick % 20 == 0:
                    print(
                        f"[CARLA-Bridge] pos=({x:6.2f}, {y:6.2f}) v={v:4.2f} m/s | "
                        f"obs={len(obs_chunks)} road=[{rmin:+.2f},{rmax:+.2f}] yl={yl_int} | "
                        f"MPC_cmd=(steer={steer_rad:+.4f} rad, accel={accel_ms2:+.3f} m/s^2)"
                    )

                tick += 1
                elapsed = time.monotonic() - t0
                if elapsed < 0.05:
                    time.sleep(0.05 - elapsed)
        except KeyboardInterrupt:
            print("\n[CARLA-Bridge] ?ang d?ng m? ph?ng...")
        finally:
            self.running = False
            try:
                telem_file.flush()
                telem_file.close()
                import os, shutil
                for _d in (os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')), '/workspace'):
                    if os.path.isdir(_d):
                        _dst = os.path.join(_d, os.path.basename(telem_path))
                        if os.path.abspath(telem_path) != os.path.abspath(_dst):
                            shutil.copy2(telem_path, _dst)
                            print(f'[CARLA-Bridge] Synced telemetry -> {_dst}')
                print(f"[CARLA-Bridge] ?? l?u {active_step} d?ng telemetry t?i {telem_path}")
            except Exception:
                pass
            try:
                self.world.apply_settings(self.original_settings)
            except Exception:
                pass
            for act in reversed(self.spawned_actors):
                if act is not None and act.is_alive:
                    try:
                        act.destroy()
                    except Exception:
                        pass
            self.data_sock.close()
            self.sd_sock.close()
            print("[CARLA-Bridge] ?? d?n d?p xong.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="host.docker.internal")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--town", default="")
    parser.add_argument("--traj", default="/workspace/mpc_upstream/configs/trajectories/reference_trajectory.csv")
    parser.add_argument("--obstacles", default="/workspace/mpc_upstream/configs/trajectories/obstacles.csv")
    parser.add_argument("--moving-obstacles", default="/workspace/mpc_upstream/configs/trajectories/moving_obstacles.csv")
    parser.add_argument("--no-obstacles", action="store_true")
    args = parser.parse_args()

    bridge = CarlaSomeIpBridge(
        args.host, args.port, args.traj,
        args.obstacles, args.moving_obstacles,
        not args.no_obstacles, args.town
    )
    bridge.run()
