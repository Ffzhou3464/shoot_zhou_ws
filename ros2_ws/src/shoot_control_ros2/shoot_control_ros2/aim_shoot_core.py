"""ROS-independent aiming and firing-window calculations shared by the UI and controller."""

from collections import deque
from dataclasses import dataclass
from math import atan2, cos, hypot, pi, sin, sqrt
from statistics import median


ROTATING_TAG_LAYOUT = {
    1: (-0.150000, 0.000000),
    2: (-0.046353, -0.142658),
    3: (0.121353, -0.088168),
    4: (0.121353, 0.088168),
    5: (-0.046353, 0.142658),
}
SIM_MOVING_CAMERA_OFFSETS = {6: 0.085, 7: 0.0, 8: -0.085}


def wrap_angle(angle):
    return (angle + pi) % (2.0 * pi) - pi


def clamp(value, low, high):
    return max(low, min(high, value))


def robust_scalar_velocity(samples):
    preferred, fallback = [], []
    for index, first in enumerate(samples):
        for second in list(samples)[index + 1:]:
            dt = second[0] - first[0]
            if dt > 1e-6:
                slope = (second[1] - first[1]) / dt
                fallback.append(slope)
                if 0.08 <= dt <= 0.80:
                    preferred.append(slope)
    values = preferred or fallback
    return median(values) if values else 0.0


def robust_xy_velocity(samples):
    return (
        robust_scalar_velocity([(s[0], s[1]) for s in samples]),
        robust_scalar_velocity([(s[0], s[2]) for s in samples]),
    )


def rotating_intersection_dx(fit, target_id, side=0):
    hub_x, hub_y = fit.get("hub_x"), fit.get("hub_y")
    if hub_x is None or hub_y is None:
        return None
    radius = 0.15 * fit.get("scale", 1.0)
    if abs(hub_y) < radius:
        dx = sqrt(max(0.0, radius * radius - hub_y * hub_y))
        return hub_x + (side * dx if side else (-dx if abs(hub_x - dx) <= abs(hub_x + dx) else dx))
    return hub_x


def choose_rotating_intersection_side(fit, target_id, omega, lead_sec=0.10, max_shift=0.30):
    hub_x, hub_y = fit.get("hub_x"), fit.get("hub_y")
    if hub_x is None or hub_y is None:
        return 0
    radius = 0.15 * fit.get("scale", 1.0)
    if abs(hub_y) >= radius:
        return 0
    offset = sqrt(max(0.0, radius * radius - hub_y * hub_y))
    left, right = hub_x - offset, hub_x + offset
    left_ok, right_ok = abs(left) <= max_shift, abs(right) <= max_shift
    if left_ok != right_ok:
        return -1 if left_ok else 1
    if abs(omega) <= 0.15 or not left_ok:
        return -1 if abs(left) <= abs(right) else 1
    x, y = fit.get("x", hub_x), fit.get("y", hub_y)
    phi = atan2(y - hub_y, x - hub_x)
    def arrival(side, x_side):
        target_phi = atan2(-hub_y, side * offset)
        delta = (target_phi - phi) % (2*pi) if omega > 0 else (phi - target_phi) % (2*pi)
        tag_time = delta / abs(omega)
        ready = abs(x_side) / 0.05 + max(0.0, lead_sec) + 0.40
        if tag_time < ready:
            tag_time += 2*pi / abs(omega)
        return tag_time
    return -1 if arrival(-1, left) <= arrival(1, right) else 1


@dataclass
class AimShootConfig:
    projectile_speed: float = 15.0
    camera_to_muzzle_offset: float = 0.21
    rotating_fire_lead: float = 0.0
    moving_fire_lead: float = 0.0
    rotating_y_low: float = -0.04
    rotating_y_high: float = 0.04
    rotating_use_y: bool = True
    lateral_tolerance: float = 0.010
    rotating_fire_x_tol: float = 0.015
    rotating_cross_tol: float = 0.010
    moving_cross_tol: float = 0.010
    hub_smooth_alpha: float = 0.25
    use_sim_time: bool = False
    max_shift: float = 0.30
    max_odom_travel: float = 0.35
    settle_hold_sec: float = 0.20
    stopped_linear_limit: float = 0.015
    stopped_angular_limit: float = 0.025
    target_lost_timeout_sec: float = 6.0
    ring_timeout_sec: float = 15.0
    rotating_timeout_sec: float = 35.0
    moving_timeout_sec: float = 18.0


@dataclass
class AimShootDecision:
    cmd_vy: float = 0.0
    should_fire: bool = False
    done: bool = False
    status: str = "WAITING"
    pred_x: float = 0.0
    pred_y: float = 0.0
    lead_ms: float = 0.0
    new_frame: bool = False


class AimShootCore:
    def __init__(self, config=None):
        self.config = config or AimShootConfig()
        self.markers = {}
        self.histories = {}
        self.velocities = {}
        self.rotating_angle_history = deque(maxlen=40)
        self.moving_offsets = dict(SIM_MOVING_CAMERA_OFFSETS) if self.config.use_sim_time else {6: 0.0, 7: 0.0, 8: 0.0}
        self._moving_offset_learned = set()
        self.locked_rotating_side = 0
        self.target_kind = None
        self.target_id = None
        self.phase = "idle"
        self.started = 0.0
        self.last_seen = 0.0
        self.last_frame_wall = 0.0
        self.last_stamp = None
        self.last_stamp_ns = 0
        self.last_mono_stamp = 0.0
        self.prev_pred_x = None
        self.prev_pred_y = None
        self.odom_pose = None
        self.linear_speed = 0.0
        self.angular_speed = 0.0
        self.odom_wall = 0.0
        self.settled_since = None
        self.hub_fit = None
        self.hub_omega = 0.0
        self.last_hub_fit_wall = 0.0
        self.frame_revision = 0
        self.session_pose = None
        self.moving_visible_ids = ()
        self.moving_center_history = deque(maxlen=20)

    def update_detections(self, markers_by_id, stamp_ns, now_wall):
        if not markers_by_id:
            self.markers = {}
            if self.last_seen > 0.0 and now_wall - self.last_seen > 0.30:
                self.hub_fit = None
                self.last_hub_fit_wall = 0.0
                self.rotating_angle_history.clear()
                self.hub_omega = 0.0
                self.moving_center_history.clear()
                self.moving_visible_ids = ()
            return False
        if stamp_ns and stamp_ns > 0:
            if stamp_ns <= self.last_stamp_ns:
                return False
            self.last_stamp_ns = stamp_ns
            stamp = stamp_ns / 1e9
        else:
            if now_wall <= (self.last_mono_stamp or 0.0):
                return False
            self.last_mono_stamp = now_wall
            stamp = now_wall
        self.last_stamp = stamp
        self.last_frame_wall = now_wall
        self.frame_revision += 1
        current = {int(k): tuple(map(float, v[:3])) for k, v in markers_by_id.items()}
        self.markers = current
        for target_id, pose in current.items():
            history = self.histories.setdefault(target_id, deque(maxlen=20))
            history.append((stamp, pose[0], pose[1], pose[2]))
            self.velocities[target_id] = robust_xy_velocity(history)
        if self.target_kind == "ring":
            target_visible = 0 in current
        elif self.target_kind == "rotating":
            target_visible = any(i in current for i in ROTATING_TAG_LAYOUT)
        elif self.target_kind == "moving":
            target_visible = any(i in current for i in (6, 7, 8))
        else:
            target_visible = bool(current)
        if target_visible:
            self.last_seen = now_wall
        ring_ids = [i for i in range(1, 6) if i in current]
        if len(ring_ids) >= 2:
            self._fit_hub(ring_ids, current, stamp, now_wall, stamp_ns)
        elif self.last_hub_fit_wall <= 0.0 or now_wall - self.last_hub_fit_wall > 0.30:
            self.hub_fit = None
            self.last_hub_fit_wall = 0.0
            self.rotating_angle_history.clear()
            self.hub_omega = 0.0
        if not self.config.use_sim_time and 7 in current:
            alpha = 0.2
            for moving_id in (6, 8):
                if moving_id in current:
                    learned = clamp(current[moving_id][0] - current[7][0], -0.25, 0.25)
                    if moving_id not in self._moving_offset_learned:
                        self.moving_offsets[moving_id] = learned
                        self._moving_offset_learned.add(moving_id)
                    else:
                        self.moving_offsets[moving_id] = (1-alpha)*self.moving_offsets[moving_id] + alpha*learned
        visible_moving = tuple(i for i in (6, 7, 8) if i in current)
        odom_fresh = self.odom_wall > 0.0 and 0.0 <= now_wall - self.odom_wall <= 1.0
        chassis_moving = (
            abs(self.linear_speed) >= self.config.stopped_linear_limit
            or abs(self.angular_speed) >= self.config.stopped_angular_limit
        )
        if odom_fresh and chassis_moving:
            self.moving_center_history.clear()
            self.moving_visible_ids = ()
        elif visible_moving:
            cx = median(current[i][0] - self.moving_offsets[i] for i in visible_moving)
            cy = median(current[i][1] for i in visible_moving)
            cz = median(current[i][2] for i in visible_moving)
            if self.moving_center_history and visible_moving != self.moving_visible_ids:
                old = self.moving_center_history[-1]
                dt = max(0.0, stamp-old[0])
                if abs(cx-old[1]) > 0.015 + 0.25*dt:
                    self.moving_center_history.clear()
            self.moving_visible_ids = visible_moving
            if not self.moving_center_history or stamp > self.moving_center_history[-1][0]:
                self.moving_center_history.append((stamp,cx,cy,cz))
        return True

    def _fit_hub(self, ids, current, stamp, now_wall, stamp_ns=0):
        layout = [ROTATING_TAG_LAYOUT[i] for i in ids]
        observed = [current[i] for i in ids]
        lx, ly = sum(p[0] for p in layout)/len(ids), sum(p[1] for p in layout)/len(ids)
        ox, oy = sum(p[0] for p in observed)/len(ids), sum(p[1] for p in observed)/len(ids)
        a = b = denom = 0.0
        for (x,y),(u,v,_) in zip(layout, observed):
            x-=lx; y-=ly; u-=ox; v-=oy
            a += x*u+y*v; b += x*v-y*u; denom += x*x+y*y
        if abs(a) + abs(b) <= 1e-8 or denom <= 1e-8:
            return
        angle = atan2(b,a)
        scale = clamp(hypot(a,b)/denom, 0.4, 1.5)
        hub_x = ox - scale*(cos(angle)*lx - sin(angle)*ly)
        hub_y = oy - scale*(sin(angle)*lx + cos(angle)*ly)
        if self.hub_fit is not None:
            moving = (
                abs(self.linear_speed) >= self.config.stopped_linear_limit
                or abs(self.angular_speed) >= self.config.stopped_angular_limit
            )
            alpha = max(0.65, self.config.hub_smooth_alpha) if moving else self.config.hub_smooth_alpha
            hub_x=(1-alpha)*self.hub_fit["hub_x"]+alpha*hub_x
            hub_y=(1-alpha)*self.hub_fit["hub_y"]+alpha*hub_y
            scale=(1-alpha)*self.hub_fit["scale"]+alpha*scale
        target_id = self.target_id if self.target_id in ROTATING_TAG_LAYOUT else ids[0]
        if target_id in ROTATING_TAG_LAYOUT:
            target_x, target_y = ROTATING_TAG_LAYOUT[target_id]
            fit_x = hub_x + scale*(cos(angle)*target_x-sin(angle)*target_y)
            fit_y = hub_y + scale*(sin(angle)*target_x+cos(angle)*target_y)
        else:
            fit_x, fit_y = current[target_id][0], current[target_id][1]
        self.hub_fit={"hub_x":hub_x,"hub_y":hub_y,"scale":scale,"angle":angle,
                      "x":fit_x,"y":fit_y,"z":median(p[2] for p in observed),
                      "stamp_ns":int(stamp_ns or 0)}
        self.last_hub_fit_wall = now_wall
        self.rotating_angle_history.append((stamp, angle))
        if len(self.rotating_angle_history)>=2:
            vals=list(self.rotating_angle_history)
            unwrapped=[vals[0]]
            for t,phi in vals[1:]: unwrapped.append((t,unwrapped[-1][1]+wrap_angle(phi-unwrapped[-1][1])))
            self.rotating_angle_history=deque(unwrapped,maxlen=40)
            self.hub_omega=clamp(robust_scalar_velocity(self.rotating_angle_history),-4.0,4.0)

    def reset_rotating_fit(self):
        self.hub_fit = None
        self.hub_omega = 0.0
        self.last_hub_fit_wall = 0.0
        self.rotating_angle_history.clear()

    def reset_tracking_history(self):
        self.markers.clear()
        self.histories.clear()
        self.velocities.clear()
        self.last_frame_wall = 0.0
        self.rotating_angle_history.clear()
        self.hub_fit = None
        self.hub_omega = 0.0
        self.last_hub_fit_wall = 0.0
        self.moving_center_history.clear()
        self.moving_visible_ids = ()

    def update_odom(self, pose_xy, linear_speed, angular_speed, now_wall):
        self.odom_pose=tuple(pose_xy) if pose_xy is not None else None
        self.linear_speed=float(linear_speed); self.angular_speed=float(angular_speed); self.odom_wall=now_wall

    def select_target(self, kind, target_id):
        self.target_kind, self.target_id = kind, int(target_id)
        return self.evaluate()

    def start_session(self, kind, target_id, now_wall, skip_moving_align=True):
        self.select_target(kind,target_id)
        self.phase=("waiting_window" if kind == "moving" and skip_moving_align else "aligning")
        self.started=now_wall; self.last_seen=now_wall
        self.prev_pred_x=self.prev_pred_y=None; self.settled_since=None
        self.locked_rotating_side=0
        self.session_pose=self.odom_pose

    def stop_session(self):
        self.phase="idle"; self.target_kind=None; self.target_id=None
        self.prev_pred_x=self.prev_pred_y=None; self.settled_since=None

    def _age_sec(self, now_wall, now_ros_ns=None):
        if now_ros_ns and self.last_stamp_ns > 0:
            return clamp((now_ros_ns-self.last_stamp_ns)/1e9, 0.0, 0.50)
        return clamp(now_wall-self.last_frame_wall, 0.0, 0.50)

    def evaluate(self, now_wall=None, now_ros_ns=None):
        target_id=self.target_id
        pose=self.markers.get(target_id) if target_id is not None else None
        if self.target_kind=="moving" and self.moving_center_history:
            history = list(self.moving_center_history)
            center = history[-1]
            vx = robust_xy_velocity(history)[0]
            cx_now = center[1]
            recent = history[-5:]
            if len(recent) >= 3 and recent[-1][0] - recent[0][0] <= 0.25:
                t_last = recent[-1][0]
                cx_now = median(sample[1] + vx * (t_last - sample[0]) for sample in recent)
            if (target_id in (6, 8) and not self.config.use_sim_time
                    and target_id not in self._moving_offset_learned):
                if pose is not None:
                    return pose[0], pose[1], pose[2], vx, "direct"
                return None
            return (cx_now + self.moving_offsets.get(target_id, 0.0),
                    center[2], center[3], vx, "moving")
        if self.target_kind=="rotating" and self.hub_fit is not None:
            if target_id not in ROTATING_TAG_LAYOUT:
                return None
            fit=self.hub_fit
            ref_wall = now_wall if now_wall is not None else self.last_frame_wall
            if now_ros_ns and fit.get("stamp_ns", 0) > 0:
                hub_age = clamp((now_ros_ns - fit["stamp_ns"]) / 1e9, 0.0, 0.50)
            elif self.last_hub_fit_wall > 0.0:
                hub_age = clamp(ref_wall - self.last_hub_fit_wall, 0.0, 0.50)
            else:
                hub_age = self._age_sec(ref_wall, now_ros_ns)
            lead=max(0.0, hub_age+max(0.0,fit["z"]+self.config.camera_to_muzzle_offset)/self.config.projectile_speed+self.config.rotating_fire_lead)
            phi_now = fit["angle"]
            history = list(self.rotating_angle_history)[-7:]
            if len(history) >= 3 and history[-1][0] - history[0][0] <= 0.30:
                t_last = history[-1][0]
                phi_now = median(phi_i + self.hub_omega * (t_last - t_i) for t_i, phi_i in history)
            phi=phi_now+self.hub_omega*lead
            lx,ly=ROTATING_TAG_LAYOUT[target_id]
            x=fit["hub_x"]+fit["scale"]*(cos(phi)*lx-sin(phi)*ly)
            y=fit["hub_y"]+fit["scale"]*(sin(phi)*lx+cos(phi)*ly)
            return x,y,fit["z"],0.0,"rotating"
        if pose is not None:
            vx = 0.0 if self.target_kind == "ring" else self.velocities.get(target_id,(0,0))[0]
            return pose[0],pose[1],pose[2],vx,"direct"
        return None

    def step(self, now_wall, now_ros_ns=None):
        decision=AimShootDecision()
        if self.phase=="idle": return decision
        limits={"ring":self.config.ring_timeout_sec,"rotating":self.config.rotating_timeout_sec,"moving":self.config.moving_timeout_sec}
        if now_wall-self.started>limits.get(self.target_kind,15.0):
            self.stop_session(); return AimShootDecision(done=True,status="TIMEOUT")
        if self.odom_wall<=0 or now_wall-self.odom_wall>1.0:
            self.stop_session(); return AimShootDecision(done=True,status="ODOM_LOST")
        if self.odom_pose is None:
            return AimShootDecision(status="WAITING_ODOM")
        if self.last_frame_wall <= 0.0 or now_wall - self.last_seen > 0.50:
            if now_wall - self.last_seen > self.config.target_lost_timeout_sec:
                self.stop_session()
                return AimShootDecision(done=True, status="TARGET_LOST")
            return AimShootDecision(status="TARGET_LOST_GRACE")
        if self.session_pose is not None and hypot(self.odom_pose[0]-self.session_pose[0], self.odom_pose[1]-self.session_pose[1]) >= self.config.max_odom_travel:
            self.stop_session(); return AimShootDecision(done=True,status="ODOM_TRAVEL_LIMIT")
        metrics=self.evaluate(now_wall, now_ros_ns)
        if metrics is None:
            if now_wall-self.last_seen>self.config.target_lost_timeout_sec:
                self.stop_session()
                return AimShootDecision(done=True,status="TARGET_LOST")
            return AimShootDecision(status="TARGET_LOST_GRACE")
        x,y,z,vx,source=metrics
        age=self._age_sec(now_wall, now_ros_ns)
        flight=max(0.0,z+self.config.camera_to_muzzle_offset)/self.config.projectile_speed
        lead=max(0.0, age+flight+(self.config.rotating_fire_lead if self.target_kind=="rotating" else self.config.moving_fire_lead))
        if self.target_kind == "ring":
            vx = 0.0
        pred_x=x+vx*lead; pred_y=y; decision.pred_x=pred_x; decision.pred_y=pred_y; decision.lead_ms=lead*1000
        stopped=abs(self.linear_speed)<self.config.stopped_linear_limit and abs(self.angular_speed)<self.config.stopped_angular_limit
        if self.phase=="aligning":
            if self.target_kind=="rotating" and source!="rotating": return AimShootDecision(status="WAITING_HUB")
            if self.target_kind=="rotating" and len(self.rotating_angle_history)<3 and now_wall-self.started<self.config.settle_hold_sec:
                return AimShootDecision(status="WAITING_HISTORY")
            if self.target_kind=="ring":
                if abs(pred_x)>self.config.lateral_tolerance:
                    speed=0.09 if abs(pred_x)>0.05 else 0.05
                    decision.cmd_vy=clamp(-1.2*pred_x,-speed,speed)
                    if not self.config.use_sim_time and 0<abs(decision.cmd_vy)<0.035:
                        decision.cmd_vy=0.035 if decision.cmd_vy>0 else -0.035
                    traveled=hypot(self.odom_pose[0]-self.session_pose[0], self.odom_pose[1]-self.session_pose[1]) if self.session_pose is not None else 0.0
                    remaining=max(0.0,self.config.max_odom_travel-traveled)
                    decision.cmd_vy=clamp(decision.cmd_vy,-remaining/0.05,remaining/0.05)
                    decision.status="ALIGNING"
                    return decision
                if stopped:
                    if self.settled_since is None: self.settled_since=now_wall
                    elif now_wall-self.settled_since>=self.config.settle_hold_sec:
                        decision.should_fire=True; decision.done=True; decision.status="READY"
                    else: decision.status="SETTLING"
                else:
                    self.settled_since=None; decision.status="SETTLING"
                return decision
            dx=pred_x
            if self.target_kind=="rotating" and self.hub_fit is not None:
                if not self.locked_rotating_side and len(self.rotating_angle_history)>=3:
                    self.locked_rotating_side=choose_rotating_intersection_side(self.hub_fit,self.target_id,self.hub_omega,lead,self.config.max_shift)
                dx=rotating_intersection_dx(self.hub_fit,self.target_id,self.locked_rotating_side)
            if abs(dx)>self.config.lateral_tolerance:
                speed=0.09 if abs(dx)>0.05 else 0.05
                decision.cmd_vy=clamp(-1.2*dx,-speed,speed)
                if not self.config.use_sim_time and 0<abs(decision.cmd_vy)<0.035: decision.cmd_vy=0.035 if decision.cmd_vy>0 else -0.035
                traveled=hypot(self.odom_pose[0]-self.session_pose[0], self.odom_pose[1]-self.session_pose[1]) if self.session_pose is not None else 0.0
                remaining=max(0.0,self.config.max_odom_travel-traveled)
                decision.cmd_vy=clamp(decision.cmd_vy,-remaining/0.05,remaining/0.05)
                decision.status="ALIGNING"; return decision
            decision.status="SETTLING"
            if stopped:
                if self.settled_since is None:self.settled_since=now_wall
                elif now_wall-self.settled_since>=self.config.settle_hold_sec:
                    self.phase="waiting_window" if self.target_kind!="ring" else "done"
                    decision.done=self.target_kind=="ring"; decision.should_fire=decision.done; decision.status="CENTERED"
            else:self.settled_since=None
            return decision
        if self.phase=="waiting_window":
            if not stopped:return AimShootDecision(status="WAITING_STOP")
            if self.target_kind=="rotating" and (
                len(self.rotating_angle_history)<5 or
                self.rotating_angle_history[-1][0]-self.rotating_angle_history[0][0]<0.12
            ): return AimShootDecision(status="WAITING_HISTORY")
            if self.target_kind=="moving" and (
                len(self.moving_center_history)<6 or
                self.moving_center_history[-1][0]-self.moving_center_history[0][0]<0.20 or
                abs(robust_xy_velocity(self.moving_center_history)[0])>0.8
            ): return AimShootDecision(status="WAITING_HISTORY")
            if self.last_stamp is None or self.frame_revision == getattr(self, "evaluated_revision", -1):return AimShootDecision(status="WAITING_FRAME")
            over_x=self.prev_pred_x is not None and (self.prev_pred_x)*(pred_x)<=0 and abs(pred_x-self.prev_pred_x)<=0.06
            over_y=self.prev_pred_y is not None and self.prev_pred_y*pred_y<=0 and abs(pred_y-self.prev_pred_y)<=0.06
            if self.target_kind=="rotating":
                direct=min(0.005,max(0.002,0.3*self.config.rotating_cross_tol))
                side=self.hub_fit is not None and abs(self.hub_fit["hub_y"])<0.15*self.hub_fit["scale"]
                hit=(abs(pred_x)<=self.config.rotating_fire_x_tol and (abs(pred_y)<=direct or (over_y and abs(pred_y)<=self.config.rotating_cross_tol))) if side else (not self.config.rotating_use_y or self.config.rotating_y_low<=pred_y<=self.config.rotating_y_high) and (abs(pred_x)<=direct or (over_x and abs(pred_x)<=self.config.rotating_cross_tol))
            else:
                direct=min(0.006,max(0.002,0.4*self.config.moving_cross_tol))
                hit=abs(pred_x)<=direct or (over_x and abs(pred_x)<=self.config.moving_cross_tol)
            decision.should_fire=bool(hit); decision.status="FIRE_WINDOW" if hit else "WAITING_WINDOW"
            self.prev_pred_x,self.prev_pred_y=pred_x,pred_y
            self.evaluated_revision=self.frame_revision
            return decision
        return decision
