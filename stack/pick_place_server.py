#!/usr/bin/env python3
"""Tabletop pick-and-place with MoveIt 2 through pymoveit2.

Takes jobs {"pick": [x, y, z], "place": [x, y, z]} (metres) from a queue folder (request.py).
Points are in the frame of the room; `start` ({"robot": [x, y, yaw_deg]}) says where the arm's
base is in that room, so the points can be brought into the arm's own frame.
"""
import glob
import json
import math
import os
import sys
import time
import traceback

from pymoveit2 import GripperCommand, connect

QUEUE = os.environ.get("PICK_PLACE_QUEUE", "/tmp/pick_place_queue")
BASE_Z = float(os.environ.get("PICK_PLACE_BASE_Z", "0.0"))  # height of panda_link0 in the room
HOVER = float(os.environ.get("PICK_PLACE_HOVER", "0.12"))  # approach height above a point
GRASP_DZ = float(os.environ.get("PICK_PLACE_GRASP_DZ", "0.0"))  # grip this far above the point given
# Direction the fingers open along, as an angle in the room (deg): 90 = the room's y axis.
FINGER_AXIS_DEG = float(os.environ.get("PICK_PLACE_FINGER_AXIS_DEG", "90.0"))
# Fixed things in the room the planner must stay clear of, as JSON:
# [{"id": "table", "position": [x, y, z], "size": [sx, sy, sz]}, ...] (room frame, metres).
# PICK_PLACE_OBSTACLES_FILE names a file with the same list.
OBSTACLES = json.loads(os.environ.get("PICK_PLACE_OBSTACLES", "[]"))
if os.environ.get("PICK_PLACE_OBSTACLES_FILE"):
    with open(os.environ["PICK_PLACE_OBSTACLES_FILE"]) as _f:
        OBSTACLES = json.load(_f)
HOVERS = [HOVER, 0.07, 0.04]  # lower approach heights to fall back on near the edge of reach
PRESS_DEPTH = float(os.environ.get("PICK_PLACE_PRESS_DEPTH", "0.01"))  # how far past the point to push
PRESS_MODE = os.environ.get("PICK_PLACE_PRESS_MODE", "press")  # "press", or "reach": go there and stay
PRESS_HOLD_S = float(os.environ.get("PICK_PLACE_PRESS_HOLD_S", "1.0"))
# Height (room frame) at which things are gripped in this cell, when it is always the same
# (cubes lying on one table); empty = use the z of the pick point given.
PICK_Z = os.environ.get("PICK_PLACE_PICK_Z", "")
# Same for putting down: the height (room frame) of the thing's centre once it stands where it goes.
PLACE_Z = os.environ.get("PICK_PLACE_PLACE_Z", "")
# How free-space moves are planned: "pilz" = Pilz PTP (the same path every time; OMPL only if
# that path is not possible), "ompl" = OMPL's sampling planner (a different path every time).
PLANNER = os.environ.get("PICK_PLACE_PLANNER", "pilz")
# Gripping something that is not a plain block (a drill): where to hold it, along its own x axis
# from the point the job gives (m); the job's "pick_yaw" (rad, about z, room frame) says how it is turned.
GRASP_DX = float(os.environ.get("PICK_PLACE_GRASP_DX", "0.0"))
# If the fingers close on nothing, try once more turned a quarter (right for cubes, wrong for a drill).
RETRY_TURNED = os.environ.get("PICK_PLACE_RETRY_TURNED", "1") == "1"
# Speed (0-1) of the straight moves down onto and up from a thing; empty = as fast as other moves.
STRAIGHT_SPEED = os.environ.get("PICK_PLACE_STRAIGHT_SPEED", "")
# How far above its resting height a thing is let go (m).
DROP = float(os.environ.get("PICK_PLACE_DROP", "0.01"))
# Go to each point by way of the ready pose turned towards it (joint 1 = its bearing), so the hand
# arrives from above and never sweeps sideways through what stands on the table.
VIA_READY = os.environ.get("PICK_PLACE_VIA_READY", "0") == "1"
TCP_OFFSET = 0.1034  # panda_link8 / panda_hand -> between the fingertips
# Hand pointing straight down, fingers opening along the base's y axis.
DOWN_XYZW = [0.9238795, -0.3826834, 0.0, 0.0]
READY = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
GRIPPER_ACTION = os.environ.get("PICK_PLACE_GRIPPER_ACTION", "panda_hand_controller/gripper_cmd")


def log(node, text):
    node.get_logger().info(text)
    print(f"[pick_place] {text}", flush=True)


class PickPlace:
    def __init__(self):
        self.robot = None
        for attempt in range(60):
            try:
                self.robot = connect("pick_place", timeout_sec=10.0)
                break
            except Exception as error:  # MoveIt 2 is not up yet
                print(f"[pick_place] waiting for MoveIt 2 ({attempt}): {error}", flush=True)
                time.sleep(2.0)
        if self.robot is None:
            raise RuntimeError("MoveIt 2 never came up")
        self.node = self.robot.node
        arm = self.robot.arm
        arm.max_velocity = 0.6
        arm.max_acceleration = 0.6
        arm.allowed_planning_time = 3.0
        arm.num_planning_attempts = 5
        self.use_planner("ompl")
        self.ee = str(arm.end_effector_name)
        self.tcp_offset = 0.0 if "tcp" in self.ee else TCP_OFFSET
        self.gripper = GripperCommand(
            node=self.node,
            gripper_joint_names=["panda_finger_joint1", "panda_finger_joint2"],
            open_gripper_joint_positions=0.04,
            closed_gripper_joint_positions=0.0,
            max_effort=40.0,
            ignore_new_calls_while_executing=False,
            gripper_command_action_name=GRIPPER_ACTION,
        )
        self.base = [0.0, 0.0, 0.0]  # x, y, yaw (deg) of the arm's base in the room
        self.finger_axis = FINGER_AXIS_DEG
        self.axis0 = FINGER_AXIS_DEG  # finger axis for this job (room, deg)
        self.flip = 0.0  # 0 or 180: which of the two equal grasps keeps the wrist inside its range
        self.scene_for = None
        log(self.node, f"ready: group={arm.group_name} end_effector={self.ee} "
                       f"base_link={arm.base_link_name} tcp_offset={self.tcp_offset}")

    def use_planner(self, which):
        arm = self.robot.arm
        if which == "pilz":
            arm.pipeline_id, arm.planner_id = "pilz_industrial_motion_planner", "PTP"
        else:
            arm.pipeline_id, arm.planner_id = "ompl", ""

    # -- frames -------------------------------------------------------------------------
    def to_base(self, p):
        x, y = float(p[0]) - self.base[0], float(p[1]) - self.base[1]
        z = (float(p[2]) if len(p) > 2 else BASE_Z) - BASE_Z
        yaw = math.radians(self.base[2])
        c, s = math.cos(-yaw), math.sin(-yaw)
        return [c * x - s * y, s * x + c * y, z]

    def down_xyzw(self):
        """Hand straight down, fingers opening along FINGER_AXIS_DEG of the room."""
        theta = self.finger_axis - self.base[2] + 90.0  # yaw of the hand in the arm's frame
        psi = theta - 45.0  # panda_link8 is 45 deg off the hand
        psi = (psi + 45.0 + 90.0) % 180.0 - 90.0 - 45.0  # the equivalent grasp nearest the usual one
        psi += self.flip
        half = math.radians(psi) / 2.0
        return [math.cos(half), math.sin(half), 0.0, 0.0]

    def add_obstacles(self):
        """Tell MoveIt 2 about the fixed things around the arm (once per place the arm stands)."""
        if not OBSTACLES or self.scene_for == tuple(self.base):
            return
        half = math.radians(-self.base[2]) / 2.0
        for o in OBSTACLES:
            try:
                size = [float(v) for v in o["size"]]
                pos = self.to_base(o["position"])
                self.robot.arm.add_collision_box(
                    id=str(o["id"]), size=size, position=pos,
                    quat_xyzw=[0.0, 0.0, math.sin(half), math.cos(half)],
                )
                log(self.node, f"obstacle {o['id']}: {[round(v, 3) for v in pos]} size {size}")
            except Exception as error:
                log(self.node, f"obstacle {o.get('id')} not added: {type(error).__name__}: {error}")
        try:
            self.robot.arm.update_planning_scene(timeout_sec=2.0)
        except Exception as error:
            log(self.node, f"planning scene not confirmed: {type(error).__name__}: {error}")
        self.scene_for = tuple(self.base)

    def finger_gap(self):
        """Distance between the fingers (m), or None if unknown."""
        try:
            state = self.gripper.joint_state
            gap = 0.0
            for name in ("panda_finger_joint1", "panda_finger_joint2"):
                gap += float(state.position[list(state.name).index(name)])
            return gap
        except Exception:
            return None

    def superseded(self):
        return bool(glob.glob(os.path.join(QUEUE, "*.json")))

    def via_ready(self, point, what):
        arm = self.robot.arm
        bearing = math.atan2(point[1], point[0])
        quat = self.down_xyzw()
        psi = 2.0 * math.atan2(quat[1], quat[0])
        q = list(READY)
        q[0] = max(-2.8, min(2.8, bearing))
        q[6] = max(-2.7, min(2.7, bearing - psi))
        start = self.arm_at_rest()
        self.use_planner("pilz")
        try:
            trajectory = arm.plan(joint_positions=q, start_joint_state=start, timeout_sec=10.0)
            ok = (trajectory is not None and bool(arm.execute(trajectory))
                  and bool(arm.wait_until_executed(timeout_sec=40.0)))
        except Exception as error:
            log(self.node, f"ready pose error: {type(error).__name__}: {error}")
            ok = False
        self.use_planner("ompl")
        log(self.node, f"ready pose towards {what} (joint 1 {q[0]:.2f}, joint 7 {q[6]:.2f}): {ok}")
        return ok

    def approach(self, point, what):
        if VIA_READY:
            self.via_ready(point, what)
        for hover in HOVERS:
            if self.move(point, hover, what=f"above {what}", tries=2 if PLANNER == "pilz" else 1):
                return hover
        return None

    def grasp(self, pick):
        """Grip what is at `pick`; if the fingers close on nothing, try again turned a quarter."""
        hover = None
        for turn in ((0.0, 90.0) if RETRY_TURNED else (0.0,)):
            self.finger_axis = self.axis0 + turn
            hover = self.approach(pick, "pick")
            if hover is None:
                return None
            self.arm_at_rest()
            if not self.move(pick, 0.0, cartesian=True, what="down to pick"):
                return None
            self.arm_at_rest()
            self.grip(close=True)
            gap = self.finger_gap()
            log(self.node, f"finger gap after closing: {gap}")
            if not self.move(pick, hover, cartesian=True, what="lift"):
                return None
            gap = self.finger_gap()
            if gap is None or gap > 0.008:
                return hover
            log(self.node, f"nothing in the hand (gap {gap:.4f}); trying the other way round")
            self.grip(close=False)
        return hover

    # -- motions ------------------------------------------------------------------------
    def move(self, point, lift=0.0, cartesian=False, what="", tries=3):
        target = [point[0], point[1], point[2] + lift + GRASP_DZ + self.tcp_offset]
        for attempt in range(tries):
            if self.superseded():
                log(self.node, 'a newer job is waiting; dropping this one')
                return False
            straight = cartesian and (attempt == 0 or bool(STRAIGHT_SPEED))
            planner = "pilz" if PLANNER == "pilz" and attempt == 0 else "ompl"
            self.use_planner(planner)
            if planner == "pilz" and not straight:
                try:
                    ok = self.move_ptp(target)
                except Exception as error:
                    log(self.node, f"Pilz PTP error: {type(error).__name__}: {error}")
                    ok = False
            else:
                speed = self.robot.arm.max_velocity
                if straight and STRAIGHT_SPEED:
                    self.robot.arm.max_velocity = float(STRAIGHT_SPEED)
                try:
                    ok = self.robot.move_to_pose(
                        position=target, quat_xyzw=self.down_xyzw(), cartesian=straight,
                        tolerance_position=0.005, tolerance_orientation=0.02, timeout_sec=40.0,
                    )
                finally:
                    self.robot.arm.max_velocity = speed
            self.use_planner("ompl")
            if ok:
                how = "straight line" if straight else planner
                log(self.node, f"moved: {what} -> {[round(v, 3) for v in target]} ({how})")
                return True
            log(self.node, f"move failed ({what}, attempt {attempt}): {self.robot.last_failure()}")
        return False

    def arm_at_rest(self, wait_s=2.0):
        """Wait until the arm has stopped; its joint positions (None if they are not known)."""
        arm = self.robot.arm
        names = list(arm.joint_names)
        end = time.monotonic() + wait_s
        while True:
            state = arm.joint_state
            try:
                index = [list(state.name).index(n) for n in names]
                speed = max((abs(state.velocity[i]) for i in index), default=0.0) if state.velocity else 0.0
                if speed < 0.01 or time.monotonic() > end:
                    if speed >= 0.01:
                        log(self.node, f"arm still moving after {wait_s} s (joint speed {speed:.3f})")
                    return [float(state.position[i]) for i in index]
            except Exception:
                if time.monotonic() > end:
                    return None
            time.sleep(0.05)

    def move_ptp(self, target):
        """Pilz PTP: the same path every time. Pilz only plans from a start state with no speed
        at all, and a simulated arm never reports exactly zero, so the start state is the arm's
        joint positions once it has stopped, with zero speed."""
        arm = self.robot.arm
        start = self.arm_at_rest()
        if start is None:
            return False
        trajectory = arm.plan(
            position=target, quat_xyzw=self.down_xyzw(), start_joint_state=start,
            tolerance_position=0.005, tolerance_orientation=0.02, timeout_sec=10.0,
        )
        if trajectory is None:
            return False
        return bool(arm.execute(trajectory)) and bool(arm.wait_until_executed(timeout_sec=40.0))

    def grip(self, close):
        try:
            sent = self.gripper.close() if close else self.gripper.open()
            done = self.gripper.wait_until_executed(timeout_sec=6.0)
            log(self.node, f"gripper {'close' if close else 'open'}: sent={sent} done={done}")
        except Exception as error:
            log(self.node, f"gripper error: {type(error).__name__}: {error}")
        time.sleep(0.5)

    def run(self, request):
        log(self.node, f"request: {json.dumps(request)}")
        start = request.get("start") or {}
        if isinstance(start, dict) and start:
            pose = start.get(request.get("robot") or "robot") or next(iter(start.values()))
            self.base = [float(pose[0]), float(pose[1]), float(pose[2]) if len(pose) > 2 else 0.0]
            log(self.node, f"base in the room: {self.base}")
        job = request.get("job") or {}
        if job.get("home"):
            return self.home()
        if "press" in job:
            self.add_obstacles()
            return self.press(job["press"])
        if "pick" not in job or "place" not in job:
            log(self.node, f"no pick/place in job: {job!r}")
            return False
        yaw = float(job.get("pick_yaw") or 0.0)
        shift = [GRASP_DX * math.cos(yaw), GRASP_DX * math.sin(yaw), 0.0]
        pick = self.to_base([a + b for a, b in zip(job["pick"], shift)])
        place = self.to_base([a + b for a, b in zip(job["place"], shift)])
        self.axis0 = self.finger_axis = FINGER_AXIS_DEG + math.degrees(yaw)
        # The two grasps half a turn apart are the same to the fingers; take the one that keeps the
        # last joint furthest from its limits at both ends (joint 7 ~ bearing of the point - hand yaw).
        self.flip, best = 0.0, None
        for flip in (0.0, 180.0, -180.0):
            self.flip = 0.0
            half = math.atan2(self.down_xyzw()[1], self.down_xyzw()[0])
            psi = math.degrees(2.0 * half) + flip
            worst = max(abs(math.degrees(math.atan2(p[1], p[0])) - psi) for p in (pick, place))
            if best is None or worst < best[0]:
                best = (worst, flip)
        self.flip = best[1]
        log(self.node, f"pick_yaw {yaw:.4f} rad; finger axis {self.axis0:.1f} deg (room); "
                       f"grasp turned {self.flip:.0f}; joint 7 at most about {best[0]:.0f} deg")
        if PICK_Z:
            pick[2] = float(PICK_Z) - BASE_Z
        if PLACE_Z:
            place[2] = float(PLACE_Z) - BASE_Z
        log(self.node, f"pick {pick} place {place} (arm frame)")
        self.add_obstacles()
        self.grip(close=False)
        if self.grasp(pick) is None:
            log(self.node, "job FAILED")
            return False
        ok = (
            self.approach(place, "place") is not None
            and self.move(place, DROP, cartesian=True, what="down to place")
        )
        self.arm_at_rest()
        self.grip(close=False)
        self.finger_axis = self.axis0
        if not ok:
            log(self.node, "job FAILED")
            return False
        self.move(place, HOVERS[1], cartesian=True, what="retreat", tries=1)
        log(self.node, "job DONE")
        return True

    def press(self, point):
        """Push a point (a button) with the closed fingertips, coming at it horizontally from the base."""
        p = self.to_base(point)
        if PRESS_MODE == "reach":
            # Bring the hand itself (panda_hand's origin, where link8 is) to the point, hand down, and stay.
            for attempt in range(3):
                planner = "pilz" if PLANNER == "pilz" and attempt == 0 else "ompl"
                self.use_planner(planner)
                try:
                    if planner == "pilz":
                        ok = self.move_ptp(p)
                    else:
                        ok = self.robot.move_to_pose(position=p, quat_xyzw=self.down_xyzw(),
                                                     tolerance_position=0.003, tolerance_orientation=0.02,
                                                     timeout_sec=40.0)
                except Exception as error:
                    log(self.node, f"reach error: {type(error).__name__}: {error}")
                    ok = False
                self.use_planner("ompl")
                if ok:
                    log(self.node, f"moved: reach -> {[round(v, 3) for v in p]} ({planner}); holding")
                    log(self.node, "job DONE")
                    return True
                log(self.node, f"move failed (reach, attempt {attempt}): {self.robot.last_failure()}")
            log(self.node, "job FAILED")
            return False
        phi = math.atan2(p[1], p[0])
        d = [math.cos(phi), math.sin(phi)]
        a = math.sqrt(0.5)
        s, c = math.sin(phi / 2.0), math.cos(phi / 2.0)
        quat = [-s * a, c * a, s * a, c * a]  # hand pointing along d, level
        reach = self.tcp_offset + 0.012 if self.tcp_offset else 0.0  # link8 -> very tip of the fingers
        self.grip(close=True)
        for what, along, cartesian in (("before the button", -0.10, False),
                                       ("press", PRESS_DEPTH, True),
                                       ("back off", -0.10, True)):
            target = [p[0] + d[0] * (along - reach), p[1] + d[1] * (along - reach), p[2]]
            ok = False
            for attempt in range(3):
                ok = self.robot.move_to_pose(
                    position=target, quat_xyzw=quat, cartesian=cartesian and attempt == 0,
                    tolerance_position=0.005, tolerance_orientation=0.02, timeout_sec=40.0,
                )
                if ok:
                    break
                log(self.node, f"move failed ({what}, attempt {attempt}): {self.robot.last_failure()}")
            if not ok:
                log(self.node, "job FAILED")
                return False
            log(self.node, f"moved: {what} -> {[round(v, 3) for v in target]}")
            if what == "press":
                time.sleep(PRESS_HOLD_S)
        log(self.node, "job DONE")
        return True

    def home(self):
        ok = self.robot.move_to_configuration(READY, timeout_sec=40.0)
        log(self.node, f"home: {ok}")
        return ok


def main() -> int:
    os.makedirs(QUEUE, exist_ok=True)
    server = PickPlace()
    once = "--once" in sys.argv
    log(server.node, f"waiting for jobs in {QUEUE}")
    while True:
        files = sorted(glob.glob(os.path.join(QUEUE, "*.json")))
        if not files:
            time.sleep(0.1)
            continue
        # Only the newest job matters: a new test has begun.
        for old in files[:-1]:
            os.remove(old)
        path = files[-1]
        try:
            with open(path) as f:
                request = json.load(f)
            os.remove(path)
            ok = server.run(request)
        except Exception:
            traceback.print_exc()
            ok = False
        if once:
            sys.stdout.flush()
            os._exit(0 if ok else 1)  # skip rclpy teardown, which aborts


if __name__ == "__main__":
    sys.exit(main())
