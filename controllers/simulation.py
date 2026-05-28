"""
controllers/simulation.py — Main simulation loop (orchestration)

İki mod destekler:
  1. run()      — Waypoint tabanlı PID kontrol (varsayılan)
  2. run_lane() — Şerit tespit + CARLA harita PID kontrol (--lane)
"""

import time
import math
import ctypes
import carla

from config import TARGET_SPEED_KMH, GOAL_M, MAX_S, FIXED_DELTA
from utils.logger import sec, log
from views.spectator import spectator_update
from views.green_line import green_line
from controllers.vehicle_controller import compute_control


# =====================================================================
#  WAYPOINT MODE — run()
# =====================================================================

def run(world, vehicle, waypoints, wmap, end_loc, minimap=None):
    """
    Main simulation loop.
    Compute control → tick → update spectator/line → telemetry → goal/time check
    """
    sec("6 – Simulation Loop  (Proportional Waypoint Control)")
    frame    = 0
    t0       = time.time()
    wp_idx   = 0
    stall_t  = 0   # zero-speed counter

    # Spectator'ı başlangıçta araca taşı (sonrası serbest kontrol)
    spec = world.get_spectator()
    spectator_update(spec, vehicle)

    print(f"  Waypoints  : {len(waypoints)}")
    print(f"  Goal       : ({end_loc.x:.0f}, {end_loc.y:.0f})")
    print(f"  Target spd : {TARGET_SPEED_KMH} km/h")
    print()
    print(f"  {'F':>6}  {'t':>5}  {'km/h':>6}  {'dist':>7}  thr   br   st")
    print(f"  {'─'*6}  {'─'*5}  {'─'*6}  {'─'*7}  {'─'*5} {'─'*4} {'─'*5}")

    while True:
        tick_start = time.perf_counter()

        # ── Compute control ──────────────────────────────────────────
        ctrl, wp_idx = compute_control(vehicle, waypoints, wp_idx)
        vehicle.apply_control(ctrl)

        # ── Simulation step ──────────────────────────────────────────
        world.tick()
        frame += 1
        elapsed = time.time() - t0

        # ── Green line + kamera takibi ────────────────────────────────
        green_line(world, vehicle, waypoints, wp_idx)
        spectator_update(spec, vehicle)

        # ── Telemetry ────────────────────────────────────────────────
        try:
            vel  = vehicle.get_velocity()
            spd  = 3.6 * math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
            loc  = vehicle.get_location()
            dist = loc.distance(waypoints[wp_idx].transform.location)
            for i in range(wp_idx, len(waypoints) - 1):
                dist += waypoints[i].transform.location.distance(
                    waypoints[i + 1].transform.location
                )
        except RuntimeError:
            print("\n  [!] Vehicle unreachable")
            return {"ok": False, "f": frame, "t": elapsed}

        # ── MiniMap ──────────────────────────────────────────────────
        if minimap:
            minimap.render(vehicle.get_transform(), waypoints, wp_idx)

        # ── Log (every 40 frames) ────────────────────────────────────
        if frame % 40 == 0:
            print(f"  {frame:>6}  {elapsed:>4.1f}s  "
                  f"{spd:>5.1f}  {dist:>6.0f}m  "
                  f"{ctrl.throttle:.2f}  {ctrl.brake:.2f}  {ctrl.steer:+.2f}")

        # ── Route completed (all waypoints consumed) ─────────────────
        if wp_idx >= len(waypoints) - 1:
            # Brake and stop
            stop = carla.VehicleControl(throttle=0.0, brake=1.0)
            for _ in range(40):   # 2s braking
                vehicle.apply_control(stop)
                world.tick()
            print(f"\n  {'═'*55}")
            print(f"  [🏁] ROUTE COMPLETED!  {elapsed:.1f}s  {frame} frames")
            print(f"  {'═'*55}")
            _wait_before_close(world, vehicle, minimap, waypoints, wp_idx)
            if minimap:
                minimap.destroy()
            return {"ok": True, "f": frame, "t": elapsed}

        # ── Stall detector (5s) ──────────────────────────────────────
        if spd < 0.5:
            stall_t += 1
            if stall_t >= 100:   # 5s = 100 ticks × 0.05s
                print(f"\n  [!] {stall_t//20}s stalled! "
                      f"RAW THROTTLE override (2s)...")
                oc = carla.VehicleControl(throttle=0.8, steer=0.0,
                                          brake=0.0, hand_brake=False)
                for _ in range(40):
                    vehicle.apply_control(oc)
                    world.tick()
                stall_t = 0
                print("  [~] Override done, back to normal.")
        else:
            stall_t = 0

        # ── Goal distance ────────────────────────────────────────────
        if dist < GOAL_M:
            # Brake smoothly
            stop = carla.VehicleControl(throttle=0.0, brake=1.0)
            for _ in range(40):
                vehicle.apply_control(stop)
                world.tick()
            print(f"\n  {'═'*55}")
            print(f"  [🏁] GOAL REACHED!  {elapsed:.1f}s  {frame} frames")
            print(f"  {'═'*55}")
            _wait_before_close(world, vehicle, minimap, waypoints, wp_idx)
            if minimap:
                minimap.destroy()
            return {"ok": True, "f": frame, "t": elapsed}

        # ── Timeout ──────────────────────────────────────────────────
        if elapsed > MAX_S:
            print(f"\n  [!] Timeout ({MAX_S}s)")
            return {"ok": False, "f": frame, "t": elapsed}

        # ── Real-time sync (gerçek zamana senkronizasyon) ────────────
        tick_elapsed = time.perf_counter() - tick_start
        sleep_time = FIXED_DELTA - tick_elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)

    return {"ok": False, "f": frame, "t": time.time() - t0}


def _wait_before_close(world, vehicle, minimap=None, waypoints=None, wp_idx=0):
    """Keep simulation visible for 5 seconds after goal reached."""
    print("  [~] Waiting 5s before cleanup...")
    for _ in range(100):  # 5s = 100 × 0.05
        wt0 = time.perf_counter()
        world.tick()
        try:
            if minimap:
                minimap.render(vehicle.get_transform(), waypoints, wp_idx)
        except Exception:
            break
        wt_elapsed = time.perf_counter() - wt0
        wt_sleep = FIXED_DELTA - wt_elapsed
        if wt_sleep > 0:
            time.sleep(wt_sleep)


# =====================================================================
#  LANE FOLLOWING MODE — run_lane()
# =====================================================================

class LaneChangeKeyboard:
    """Windows global key polling for lane-change commands."""

    VK_LEFT = 0x25
    VK_RIGHT = 0x27
    VK_A = 0x41
    VK_D = 0x44
    VK_1 = 0x31
    VK_2 = 0x32
    VK_3 = 0x33

    def __init__(self):
        self._last_pressed = False
        self._last_command = None
        self._last_weather_pressed = False

    def poll(self):
        pressed_left = self._down(self.VK_A) or self._down(self.VK_LEFT)
        pressed_right = self._down(self.VK_D) or self._down(self.VK_RIGHT)
        pressed = pressed_left or pressed_right

        command = None
        if pressed and not self._last_pressed:
            if pressed_left:
                command = "left"
            elif pressed_right:
                command = "right"

        self._last_pressed = pressed
        self._last_command = command
        return command

    def poll_weather(self):
        pressed_1 = self._down(self.VK_1)
        pressed_2 = self._down(self.VK_2)
        pressed_3 = self._down(self.VK_3)
        pressed = pressed_1 or pressed_2 or pressed_3

        weather = None
        if pressed and not self._last_weather_pressed:
            if pressed_1:
                weather = "sunny"
            elif pressed_2:
                weather = "rainy"
            elif pressed_3:
                weather = "snowy"

        self._last_weather_pressed = pressed
        return weather

    @staticmethod
    def _down(vk):
        state = ctypes.windll.user32.GetAsyncKeyState(vk)
        return bool(state & 0x8000 or state & 0x0001)


def run_lane(world, vehicle, end_loc=None, initial_lane_change=None, client=None,
             waypoints=None, guide_route=False):
    """
    Lane-following simulation loop.

    The vehicle drives by detecting lane markings with OpenCV,
    not by following pre-computed waypoints.

    Args:
        world: CARLA world
        vehicle: spawned vehicle actor
        end_loc: optional goal location (if None, drives indefinitely)
        initial_lane_change: optional initial lane change direction
        client: CARLA client (for traffic manager)
        waypoints: optional route waypoints from MapNavigator/GlobalRoutePlanner.
        guide_route: when True, route waypoints take over steering. The default
            keeps the old camera-based lane-following mechanics and only uses
            map data around junctions.

    Returns:
        dict with ok, f (frames), t (time)
    """
    # Lazy imports — bu modüller sadece lane modunda gerekli
    from views.lane_camera import LaneCamera
    from views.lane_dashboard import LaneDashboard
    from models.lane_detector import LaneDetector
    from controllers.lane_controller import LaneController
    from controllers.traffic_light_controller import CameraTrafficLightDetector

    sec("6 – Simulation Loop  (Pure Vision Mode)")

    # ── Initialize components ────────────────────────────────────────
    cam = LaneCamera(world, vehicle)
    detector = LaneDetector()
    controller = LaneController()
    dashboard = LaneDashboard()
    tl_detector = CameraTrafficLightDetector()
    keyboard = LaneChangeKeyboard()
    spec = world.get_spectator()
    traffic_manager = None
    tm_lane_change = None
    route_lock = None

    if client is not None and not guide_route:
        try:
            traffic_manager = client.get_trafficmanager()
            traffic_manager.set_synchronous_mode(True)
            traffic_manager.auto_lane_change(vehicle, False)
            traffic_manager.random_left_lanechange_percentage(vehicle, 0)
            traffic_manager.random_right_lanechange_percentage(vehicle, 0)
            traffic_manager.distance_to_leading_vehicle(vehicle, 8.0)
            traffic_manager.set_desired_speed(vehicle, 30.0)
            vehicle.set_autopilot(True, traffic_manager.get_port())
            if waypoints and len(waypoints) >= 2:
                route_lock = _TrafficManagerRouteLock(traffic_manager, vehicle, waypoints)
                route_lock.reload(world=world, force=True)
            log("Traffic Manager lane keeping enabled at 30 km/h")
        except Exception as exc:
            traffic_manager = None
            route_lock = None
            vehicle.set_autopilot(False)
            log(f"Traffic Manager unavailable, falling back to local PID: {exc}", "!")

    # Wait for first camera frame
    log("Waiting for camera frame...")
    for _ in range(10):
        tick_frame = world.tick()
        cam.wait_for_frame(tick_frame)
    if cam.frame is None:
        log("No camera frame received!", "!")

    # ── Initial throttle burst to get the vehicle moving ──────────
    if traffic_manager is None:
        log("Gentle initial roll...")
        kick = carla.VehicleControl(throttle=0.35, steer=0.0, brake=0.0)
        for _ in range(8):
            vehicle.apply_control(kick)
            tick_frame = world.tick()
            cam.wait_for_frame(tick_frame)

    if initial_lane_change:
        if traffic_manager is not None:
            tm_lane_change = _start_tm_lane_change(traffic_manager, vehicle, initial_lane_change)
            if route_lock is not None:
                route_lock.mark_manual_lane_change(world)
            log(f"Initial Traffic Manager lane change requested: {initial_lane_change}")
        elif controller.request_lane_change(initial_lane_change):
            log(f"Initial lane change requested: {initial_lane_change}")

    frame = 0
    t0 = time.time()
    stall_t = 0
    assist_frames = 0
    wp_idx = 0
    route_guided = bool(guide_route and waypoints and len(waypoints) >= 2)

    goal_str = f"({end_loc.x:.0f}, {end_loc.y:.0f})" if end_loc else "None (free drive)"
    mode_str = "ROUTE-GUIDED LANE (map route + camera overlay)" if route_guided else "TRAFFIC MANAGER LANE KEEPING (OpenCV overlay)"
    print(f"  Mode       : {mode_str}")
    print(f"  Goal       : {goal_str}")
    print(f"  Control    : {'Route lane-center PID' if route_guided else 'Traffic Manager at 30 km/h, local PID fallback'}")
    if route_guided:
        print(f"  Waypoints  : {len(waypoints)}")
    print()
    print(f"  {'F':>6}  {'t':>5}  {'km/h':>6}  {'off':>6}  {'curv':>7}  {'conf':>5}  {'steer':>6}  {'TL':>8}")
    print(f"  {'─'*6}  {'─'*5}  {'─'*6}  {'─'*6}  {'─'*7}  {'─'*5}  {'─'*6}  {'─'*8}")

    while True:
        # ── Get camera frame ─────────────────────────────────────────
        raw = cam.frame

        # ── Detect lanes (OpenCV) ─────────────────────────────────────
        lane_result = detector.process(raw)

        # ── Detect traffic lights (OpenCV HSV) ────────────────────────
        tl_result = tl_detector.process(raw)

        # ── Compute speed ────────────────────────────────────────────
        vel = vehicle.get_velocity()
        spd = 3.6 * math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)

        # ── Junction Check ───────────────────────────────────────────
        loc = vehicle.get_location()
        wp = world.get_map().get_waypoint(loc)
        in_junction = wp.is_junction if wp else False

        # ── Compute control ──────────────────────────────────────────
        obey_camera_light = traffic_manager is None and tl_result.should_stop

        if traffic_manager is not None:
            tm_lane_change = _update_tm_lane_change(
                traffic_manager, vehicle, tm_lane_change)
            if route_lock is not None:
                route_lock.update(world, frame, tm_lane_change is not None)

        if obey_camera_light:
            # Kırmızı ışık — fren uygula, mevcut direksiyonu koru
            brake_val = tl_result.brake_intensity()
            last_steer = controller.last_pid.get("steer", 0.0)
            if spd < 1.0:
                ctrl = carla.VehicleControl(
                    throttle=0.0, brake=0.5,
                    steer=float(last_steer))
            else:
                ctrl = carla.VehicleControl(
                    throttle=0.0, brake=float(brake_val),
                    steer=float(last_steer))
            vehicle.apply_control(ctrl)
        elif traffic_manager is not None:
            ctrl = vehicle.get_control()
        else:
            if route_guided:
                # Keep the selected map route; camera processing still feeds the dashboard/overlay.
                ctrl, wp_idx = controller.compute_route(vehicle, spd, waypoints, wp_idx)
            else:
                # Local fallback when Traffic Manager is unavailable.
                ctrl = controller.compute_map(world, vehicle, spd)
            if assist_frames > 0:
                ctrl.throttle = max(float(ctrl.throttle), 0.45)
                ctrl.brake = 0.0
                assist_frames -= 1
            vehicle.apply_control(ctrl)

        # ── Tick ─────────────────────────────────────────────────────
        tick_frame = world.tick()
        cam.wait_for_frame(tick_frame)
        frame += 1
        elapsed = time.time() - t0

        # ── Spectator ────────────────────────────────────────────────
        spectator_update(spec, vehicle)
        _draw_carla_lane_debug(world, vehicle, controller.debug_lane_waypoint)

        # ── Dashboard ────────────────────────────────────────────────
        lane_state_ui = "JUNCTION" if (not obey_camera_light and in_junction) else controller.lane_change_state
        if not dashboard.render(
                lane_result, spd, ctrl.steer, frame,
                lane_state_ui, controller.target_offset_m,
                tl_state=tl_result.state,
                tl_confirmed=tl_result.confirmed):
            print("\n  [!] Window closed")
            vehicle.set_autopilot(False)
            _cleanup_lane(cam, dashboard)
            return {"ok": False, "f": frame, "t": elapsed}

        command = dashboard.consume_command() or keyboard.poll()
        if command:
            if traffic_manager is not None:
                if route_lock is not None and route_lock.blocks_lane_change(world):
                    log(f"Lane change held near junction to keep selected route: {command}", "!")
                else:
                    tm_lane_change = _start_tm_lane_change(traffic_manager, vehicle, command)
                    if route_lock is not None:
                        route_lock.mark_manual_lane_change(world)
                    log(f"Traffic Manager lane change started: {command}")
            elif controller.request_lane_change(command):
                log(f"Lane change requested: {command}")

        weather_command = dashboard.consume_weather() or keyboard.poll_weather()
        if weather_command:
            _apply_weather(world, weather_command)

        # ── Console log (every 20 frames) ────────────────────────────
        if frame % 20 == 0:
            off = lane_result.lateral_offset_m
            curv = lane_result.curvature_m
            conf = lane_result.confidence * 100
            det = "✓" if lane_result.detected else "✗"

            tl_txt = ""
            if tl_result.state == "red":
                tl_txt = "🔴 RED" + (" STOP" if tl_result.confirmed else "")
            elif tl_result.state == "green":
                tl_txt = "🟢 GREEN"

            print(f"  {frame:>6}  {elapsed:>4.1f}s  "
                  f"{spd:>5.1f}  {off:>+5.2f}m  "
                  f"{curv:>6.0f}m  {conf:>4.0f}%  "
                  f"{ctrl.steer:+.3f}  {tl_txt:<8s}  "
                  f"{controller.lane_change_state:<6s}  {det}")

        # ── Goal check ───────────────────────────────────────────────
        if end_loc:
            loc = vehicle.get_location()
            dist = loc.distance(end_loc)
            route_done = route_guided and wp_idx >= len(waypoints) - 1
            if route_done or dist < GOAL_M:
                vehicle.set_autopilot(False)
                stop = carla.VehicleControl(throttle=0.0, brake=1.0)
                for _ in range(40):
                    vehicle.apply_control(stop)
                    world.tick()
                print(f"\n  {'═'*55}")
                print(f"  [🏁] GOAL REACHED!  {elapsed:.1f}s  {frame} frames")
                print(f"  {'═'*55}")
                _cleanup_lane(cam, dashboard)
                return {"ok": True, "f": frame, "t": elapsed}

        # ── Stall detector ───────────────────────────────────────────
        if obey_camera_light:
            stall_t = 0  # kırmızı ışıkta durma stall değil
        elif spd < 0.5:
            stall_t += 1
            if stall_t >= 40:
                print(f"\n  [!] {stall_t//20}s stalled! low-speed assist armed...")
                assist_frames = 20
                stall_t = 0
        else:
            stall_t = 0

        # ── Timeout ──────────────────────────────────────────────────
        if elapsed > MAX_S:
            print(f"\n  [!] Timeout ({MAX_S}s)")
            vehicle.set_autopilot(False)
            _cleanup_lane(cam, dashboard)
            return {"ok": False, "f": frame, "t": elapsed}

    vehicle.set_autopilot(False)
    _cleanup_lane(cam, dashboard)
    return {"ok": False, "f": frame, "t": time.time() - t0}


# =====================================================================
#  LANE MODE YARDIMCI FONKSİYONLAR
# =====================================================================

def _cleanup_lane(cam, dashboard):
    """Destroy camera and dashboard."""
    try:
        cam.destroy()
    except Exception:
        pass
    try:
        dashboard.destroy()
    except Exception:
        pass


def _set_tm_path(traffic_manager, vehicle, waypoints):
    path = []
    last_loc = None

    current_loc = vehicle.get_location()
    path.append(carla.Location(current_loc.x, current_loc.y, current_loc.z))
    last_loc = current_loc

    for wp in waypoints:
        loc = _route_point_location(wp)
        if loc is None:
            continue
        if last_loc is not None and loc.distance(last_loc) < 2.0:
            continue
        path.append(carla.Location(loc.x, loc.y, loc.z))
        last_loc = loc

    if len(path) < 2:
        return

    try:
        traffic_manager.set_path(vehicle, path, True)
        log(f"Traffic Manager route path loaded: {len(path)} points")
    except Exception as exc:
        log(f"Traffic Manager route path could not be loaded: {exc}", "!")


def _route_point_location(point):
    if isinstance(point, carla.Location):
        return point
    transform = getattr(point, "transform", None)
    if transform is not None:
        return transform.location
    return None


class _TrafficManagerRouteLock:
    """Keep Traffic Manager attached to the user-selected map route."""

    def __init__(self, traffic_manager, vehicle, waypoints):
        self.traffic_manager = traffic_manager
        self.vehicle = vehicle
        self.waypoints = waypoints or []
        self.wp_idx = 0
        self._last_reload_frame = -999
        self._last_lane_change_active = False
        self._locked_road_id = None
        self._locked_section_id = None
        self._locked_lane_id = None
        self._accept_lane_after_manual_change = False
        self._manual_lane_change_pending = False
        self._manual_start_road_id = None
        self._manual_start_section_id = None
        self._manual_start_lane_id = None
        self._manual_pending_frames = 0
        self._last_path_key = None
        self._last_lane_correction_frame = -999

    def update(self, world, frame, lane_change_active):
        if len(self.waypoints) < 2:
            return

        self._disable_uncommanded_lane_changes()

        loc = self.vehicle.get_location()
        current_wp = self._current_waypoint(world, loc)
        self.wp_idx = self._nearest_index(loc)

        if current_wp is not None and not lane_change_active:
            if self._manual_lane_change_pending:
                self._update_manual_lane_change_lock(current_wp)
            else:
                self._refresh_lane_lock(current_wp)

        preserve_locked_lane = not self._manual_lane_change_pending
        if current_wp is not None and preserve_locked_lane and not lane_change_active:
            route_lane_wp = self._required_route_lane_before_maneuver(current_wp)
            if route_lane_wp is not None and current_wp.lane_id != route_lane_wp.lane_id:
                self._lock_to(route_lane_wp)
                if frame - self._last_lane_correction_frame >= 50:
                    self.reload(
                        world=world,
                        force=True,
                        frame=frame,
                        preserve_locked_lane=True,
                        smooth_correction=True,
                    )
                    self._last_lane_correction_frame = frame
                self._last_lane_change_active = lane_change_active
                return

        needs_reload = False
        if preserve_locked_lane and not lane_change_active and self._near_route_maneuver(self.wp_idx):
            needs_reload = True
        if self._off_selected_route(world, loc, self.wp_idx):
            needs_reload = True
        if self._last_lane_change_active and not lane_change_active:
            needs_reload = True
        if current_wp is not None and preserve_locked_lane and not lane_change_active:
            if self._uncommanded_lane_change_detected(current_wp):
                if frame - self._last_lane_correction_frame >= 50:
                    self.reload(
                        world=world,
                        force=True,
                        frame=frame,
                        preserve_locked_lane=True,
                        smooth_correction=True,
                    )
                    self._last_lane_correction_frame = frame
                self._last_lane_change_active = lane_change_active
                return

        self._last_lane_change_active = lane_change_active
        if needs_reload and frame - self._last_reload_frame >= 60:
            self.reload(world=world, frame=frame, preserve_locked_lane=preserve_locked_lane)

    def blocks_lane_change(self, world):
        if len(self.waypoints) < 2:
            return False
        loc = self.vehicle.get_location()
        idx = self._nearest_index(loc)
        current_wp = self._current_waypoint(world, loc)
        return bool((current_wp and current_wp.is_junction) or self._near_route_junction(idx))

    def mark_manual_lane_change(self, world):
        self._accept_lane_after_manual_change = True
        self._manual_lane_change_pending = True
        self._manual_pending_frames = 0
        current_wp = self._current_waypoint(world, self.vehicle.get_location())
        if current_wp is not None:
            self._manual_start_road_id = current_wp.road_id
            self._manual_start_section_id = current_wp.section_id
            self._manual_start_lane_id = current_wp.lane_id
        self.reload(world=world, force=True, preserve_locked_lane=False)

    def reload(self, world=None, force=False, frame=None,
               preserve_locked_lane=True, smooth_correction=False):
        if len(self.waypoints) < 2:
            return
        if not force and frame is not None and frame - self._last_reload_frame < 60:
            return

        self._disable_uncommanded_lane_changes()

        loc = self.vehicle.get_location()
        current_wp = self._current_waypoint(world, loc) if world is not None else None
        if current_wp is not None and not self._manual_lane_change_pending:
            self._refresh_lane_lock(current_wp)

        self.wp_idx = self._nearest_index(loc)
        remaining = self.waypoints[self.wp_idx:]
        if len(remaining) < 2 and self.wp_idx > 0:
            remaining = self.waypoints[self.wp_idx - 1:]

        if world is not None and current_wp is not None and preserve_locked_lane:
            remaining = self._same_lane_until_junction(world, current_wp, remaining)

        if smooth_correction and current_wp is not None:
            remaining = self._smooth_return_to_locked_lane(current_wp, remaining)

        path_key = self._path_key(remaining)
        if not force and path_key == self._last_path_key:
            return

        _set_tm_path(self.traffic_manager, self.vehicle, remaining)
        self._last_path_key = path_key
        if frame is not None:
            self._last_reload_frame = frame

    def _disable_uncommanded_lane_changes(self):
        try:
            self.traffic_manager.auto_lane_change(self.vehicle, False)
            self.traffic_manager.random_left_lanechange_percentage(self.vehicle, 0)
            self.traffic_manager.random_right_lanechange_percentage(self.vehicle, 0)
        except Exception:
            pass

    def _nearest_index(self, loc):
        search_from = max(0, self.wp_idx - 12)
        search_to = min(len(self.waypoints), self.wp_idx + 80)
        if search_from >= search_to:
            return self.wp_idx

        best_i = self.wp_idx
        best_dist = float("inf")
        for i in range(search_from, search_to):
            dist = loc.distance(self.waypoints[i].transform.location)
            if dist < best_dist:
                best_i = i
                best_dist = dist
        return best_i

    def _near_route_junction(self, idx):
        ahead = self.waypoints[idx:min(len(self.waypoints), idx + 22)]
        return any(getattr(wp, "is_junction", False) for wp in ahead)

    def _near_route_maneuver(self, idx):
        return self._route_maneuver_index(idx) is not None

    def _route_maneuver_index(self, idx):
        if idx >= len(self.waypoints):
            return None

        start_wp = self.waypoints[idx]
        start_yaw = start_wp.transform.rotation.yaw
        last_loc = start_wp.transform.location
        distance = 0.0

        for i in range(idx + 1, min(len(self.waypoints), idx + 48)):
            wp = self.waypoints[i]
            loc = wp.transform.location
            distance += loc.distance(last_loc)
            last_loc = loc

            road_changed = (
                wp.road_id != start_wp.road_id or
                wp.section_id != start_wp.section_id
            )
            heading_changed = abs(self._yaw_delta(start_yaw, wp.transform.rotation.yaw)) > 28.0
            if getattr(wp, "is_junction", False) or road_changed or heading_changed:
                return i if distance <= 95.0 else None
        return None

    def _yaw_delta(self, yaw_a, yaw_b):
        return (yaw_b - yaw_a + 180.0) % 360.0 - 180.0

    def _required_route_lane_before_maneuver(self, current_wp):
        if current_wp.is_junction:
            return None

        maneuver_idx = self._route_maneuver_index(self.wp_idx)
        if maneuver_idx is None:
            return None

        route_lane_wp = None
        for wp in self.waypoints[self.wp_idx:maneuver_idx]:
            same_segment = (
                wp.road_id == current_wp.road_id and
                wp.section_id == current_wp.section_id
            )
            if same_segment:
                route_lane_wp = wp

        if route_lane_wp is None:
            return None

        dist = current_wp.transform.location.distance(route_lane_wp.transform.location)
        if dist > 85.0:
            return None
        return route_lane_wp

    def _current_waypoint(self, world, loc):
        if world is None:
            return None
        try:
            return world.get_map().get_waypoint(
                loc,
                project_to_road=True,
                lane_type=carla.LaneType.Driving,
            )
        except Exception:
            return None

    def _refresh_lane_lock(self, current_wp):
        if current_wp.is_junction:
            return
        if self._locked_road_id is None:
            self._lock_to(current_wp)
            return
        same_segment = (
            current_wp.road_id == self._locked_road_id and
            current_wp.section_id == self._locked_section_id
        )
        if not same_segment:
            self._lock_to(current_wp)

    def _lock_to(self, wp):
        self._locked_road_id = wp.road_id
        self._locked_section_id = wp.section_id
        self._locked_lane_id = wp.lane_id

    def _uncommanded_lane_change_detected(self, current_wp):
        if self._locked_lane_id is None or current_wp.is_junction:
            return False
        same_segment = (
            current_wp.road_id == self._locked_road_id and
            current_wp.section_id == self._locked_section_id
        )
        return same_segment and current_wp.lane_id != self._locked_lane_id

    def _update_manual_lane_change_lock(self, current_wp):
        if current_wp.is_junction:
            return

        self._manual_pending_frames += 1
        changed_lane = (
            current_wp.road_id != self._manual_start_road_id or
            current_wp.section_id != self._manual_start_section_id or
            current_wp.lane_id != self._manual_start_lane_id
        )
        timeout = self._manual_pending_frames >= 140

        if changed_lane or timeout:
            self._lock_to(current_wp)
            self._accept_lane_after_manual_change = False
            self._manual_lane_change_pending = False
            self._manual_pending_frames = 0
            log(f"Manual lane change locked to selected route lane: road={current_wp.road_id}, lane={current_wp.lane_id}")

    def _same_lane_until_junction(self, world, current_wp, remaining):
        if self._locked_lane_id is None:
            return remaining

        wmap = world.get_map()
        adjusted = []
        last_locked_wp = None
        last_route_wp = None
        for wp in remaining:
            same_segment = (
                wp.road_id == self._locked_road_id and
                wp.section_id == self._locked_section_id
            )
            if not same_segment:
                adjusted.append(wp)
                last_route_wp = wp
                continue

            locked_wp = self._project_route_wp_to_locked_lane(wmap, wp)

            if (locked_wp is not None and
                    locked_wp.lane_type == carla.LaneType.Driving and
                    self._stays_on_selected_route_corridor(wp, locked_wp)):
                adjusted.append(locked_wp)
                last_locked_wp = locked_wp
            else:
                fallback_wp = self._advance_locked_lane_on_route(last_locked_wp, last_route_wp, wp)
                if fallback_wp is not None:
                    adjusted.append(fallback_wp)
                    last_locked_wp = fallback_wp
            last_route_wp = wp
        return adjusted

    def _project_route_wp_to_locked_lane(self, wmap, route_wp):
        try:
            return wmap.get_waypoint_xodr(
                route_wp.road_id,
                self._locked_lane_id,
                route_wp.s,
            )
        except Exception:
            return None

    def _advance_locked_lane_on_route(self, last_locked_wp, last_route_wp, route_wp):
        if last_locked_wp is None:
            return None
        if last_route_wp is None:
            step = 2.0
        else:
            step = last_route_wp.transform.location.distance(route_wp.transform.location)
            step = max(1.0, min(step, 4.0))

        try:
            candidates = last_locked_wp.next(step)
        except Exception:
            return None
        if not candidates:
            return None

        valid = []
        for candidate in candidates:
            if candidate.road_id != route_wp.road_id:
                continue
            if candidate.section_id != route_wp.section_id:
                continue
            if candidate.lane_id != self._locked_lane_id:
                continue
            if candidate.lane_type != carla.LaneType.Driving:
                continue
            if not self._stays_on_selected_route_corridor(route_wp, candidate):
                continue
            valid.append(candidate)

        if not valid:
            return None
        return min(valid, key=lambda wp: wp.transform.location.distance(route_wp.transform.location))

    def _smooth_return_to_locked_lane(self, current_wp, remaining):
        if not remaining:
            return remaining

        target_idx = None
        target_loc = None
        target_forward = None
        for i, point in enumerate(remaining[:12]):
            loc = _route_point_location(point)
            if loc is None:
                continue
            dist = current_wp.transform.location.distance(loc)
            if dist >= 24.0:
                target_idx = i
                target_loc = loc
                transform = getattr(point, "transform", None)
                if transform is not None:
                    target_forward = transform.get_forward_vector()
                break
        if target_idx is None or target_loc is None:
            return remaining

        start = self.vehicle.get_location()
        vehicle_tf = self.vehicle.get_transform()
        start_forward = vehicle_tf.get_forward_vector()
        direct = target_loc - start
        direct_len = max((direct.x ** 2 + direct.y ** 2) ** 0.5, 1.0)
        if target_forward is None:
            target_forward = carla.Vector3D(direct.x / direct_len, direct.y / direct_len, 0.0)

        handle = min(max(direct_len * 0.45, 8.0), 18.0)
        p0 = start
        p1 = start + carla.Location(
            x=start_forward.x * handle,
            y=start_forward.y * handle,
            z=0.0,
        )
        p2 = target_loc - carla.Location(
            x=target_forward.x * handle,
            y=target_forward.y * handle,
            z=0.0,
        )
        p3 = target_loc

        blend = [self._bezier_location(p0, p1, p2, p3, t)
                 for t in (0.14, 0.28, 0.42, 0.56, 0.70, 0.84)]
        return blend + remaining[target_idx:]

    def _bezier_location(self, p0, p1, p2, p3, t):
        u = 1.0 - t
        return carla.Location(
            x=(u ** 3) * p0.x + 3 * (u ** 2) * t * p1.x + 3 * u * (t ** 2) * p2.x + (t ** 3) * p3.x,
            y=(u ** 3) * p0.y + 3 * (u ** 2) * t * p1.y + 3 * u * (t ** 2) * p2.y + (t ** 3) * p3.y,
            z=(u ** 3) * p0.z + 3 * (u ** 2) * t * p1.z + 3 * u * (t ** 2) * p2.z + (t ** 3) * p3.z,
        )

    def _path_key(self, route_points):
        key = []
        for point in route_points[:16]:
            if hasattr(point, "road_id"):
                key.append((
                    point.road_id,
                    getattr(point, "section_id", None),
                    getattr(point, "lane_id", None),
                    round(getattr(point, "s", 0.0), 1),
                ))
                continue
            loc = _route_point_location(point)
            if loc is not None:
                key.append(("loc", round(loc.x, 1), round(loc.y, 1)))
        return tuple(key)

    def _stays_on_selected_route_corridor(self, route_wp, candidate_wp):
        if candidate_wp.road_id != route_wp.road_id:
            return False
        if candidate_wp.section_id != route_wp.section_id:
            return False

        route_loc = route_wp.transform.location
        cand_loc = candidate_wp.transform.location
        max_offset = max(getattr(route_wp, "lane_width", 3.5) * 2.25, 8.0)
        return route_loc.distance(cand_loc) <= max_offset

    def _off_selected_route(self, world, loc, idx):
        try:
            current_wp = world.get_map().get_waypoint(
                loc,
                project_to_road=True,
                lane_type=carla.LaneType.Driving,
            )
        except Exception:
            return False
        if current_wp is None:
            return False

        nearby = self.waypoints[max(0, idx - 10):min(len(self.waypoints), idx + 24)]
        if not nearby:
            return False

        nearest_route_wp = min(nearby, key=lambda wp: loc.distance(wp.transform.location))
        if loc.distance(nearest_route_wp.transform.location) > 7.0:
            return True

        same_route_road = any(
            wp.road_id == current_wp.road_id and
            (not getattr(current_wp, "is_junction", False) or wp.section_id == current_wp.section_id)
            for wp in nearby
        )
        if same_route_road:
            return False

        return loc.distance(nearest_route_wp.transform.location) > 4.5


def _start_tm_lane_change(traffic_manager, vehicle, direction):
    vehicle.set_autopilot(False)
    vehicle.set_autopilot(True, traffic_manager.get_port())
    traffic_manager.auto_lane_change(vehicle, False)
    traffic_manager.set_desired_speed(vehicle, 30.0)
    _force_tm_lane_change(traffic_manager, vehicle, direction)
    return {
        "direction": direction,
        "frames": 0,
    }


def _update_tm_lane_change(traffic_manager, vehicle, task):
    if not task:
        return None

    task["frames"] += 1
    _force_tm_lane_change(traffic_manager, vehicle, task["direction"])

    if task["frames"] >= 12:
        log(f"Traffic Manager lane change burst sent: {task['direction']}")
        return None

    return task


def _force_tm_lane_change(traffic_manager, vehicle, direction):
    traffic_manager.force_lane_change(vehicle, direction == "right")


def _apply_weather(world, mode):
    presets = {
        "sunny": carla.WeatherParameters(
            cloudiness=5.0,
            precipitation=0.0,
            precipitation_deposits=0.0,
            wind_intensity=5.0,
            sun_azimuth_angle=45.0,
            sun_altitude_angle=70.0,
            fog_density=0.0,
            wetness=0.0,
        ),
        "rainy": carla.WeatherParameters(
            cloudiness=85.0,
            precipitation=85.0,
            precipitation_deposits=75.0,
            wind_intensity=45.0,
            sun_azimuth_angle=45.0,
            sun_altitude_angle=25.0,
            fog_density=15.0,
            wetness=85.0,
        ),
        "snowy": carla.WeatherParameters(
            cloudiness=95.0,
            precipitation=20.0,
            precipitation_deposits=90.0,
            wind_intensity=35.0,
            sun_azimuth_angle=45.0,
            sun_altitude_angle=18.0,
            fog_density=45.0,
            fog_distance=25.0,
            wetness=100.0,
        ),
    }

    weather = presets.get(mode)
    if weather is None:
        return

    world.set_weather(weather)
    log(f"Weather changed: {mode}")


def _draw_carla_lane_debug(world, vehicle, target_wp=None):
    """Draw lane-following guide lines directly inside the CARLA viewport."""
    try:
        wmap = world.get_map()
        wp = target_wp or wmap.get_waypoint(
            vehicle.get_location(),
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        if wp is None:
            return

        waypoints = [wp]
        current = wp
        for _ in range(18):
            nxt = current.next(2.5)
            if not nxt:
                break
            current = nxt[0]
            waypoints.append(current)

        life = 0.11
        z_lift = carla.Location(z=0.08)
        for a, b in zip(waypoints, waypoints[1:]):
            ar = a.transform.get_right_vector()
            br = b.transform.get_right_vector()
            half_a = max(a.lane_width * 0.5, 1.5)
            half_b = max(b.lane_width * 0.5, 1.5)

            a_center = a.transform.location + z_lift
            b_center = b.transform.location + z_lift
            a_left = a_center - carla.Location(x=ar.x * half_a, y=ar.y * half_a)
            b_left = b_center - carla.Location(x=br.x * half_b, y=br.y * half_b)
            a_right = a_center + carla.Location(x=ar.x * half_a, y=ar.y * half_a)
            b_right = b_center + carla.Location(x=br.x * half_b, y=br.y * half_b)

            world.debug.draw_line(a_left, b_left, thickness=0.12,
                                  color=carla.Color(0, 255, 255), life_time=life)
            world.debug.draw_line(a_right, b_right, thickness=0.12,
                                  color=carla.Color(255, 0, 255), life_time=life)
            world.debug.draw_line(a_center, b_center, thickness=0.08,
                                  color=carla.Color(255, 220, 0), life_time=life)
    except Exception:
        pass
