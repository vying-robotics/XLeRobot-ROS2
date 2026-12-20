#!/usr/bin/env python3
"""Safety layer 2: people and animals seen by ZEDs slow and stop base and arms.

    ros2 launch xlerobot_navigation robot.launch.py people:=true       # starts this node, enables collision monitor's
                                                                       #   people zones (config/collision_monitor.yaml)
    ros2 launch xlerobot_navigation zed.launch.py detect:=true         # ZED SDK person / animal detection on both ZEDs

Reads ZED SDK object detections (zed_msgs/ObjectsStamped, positions in each camera's left frame)
        from front and rear ZED, keeps people and animals above min_confidence,
        moves them into base_footprint (TF) and publishes them as a point cloud at publish_rate.
    Collision monitor reads that cloud as its `people` source:
        slow to 30 % while one is within 0.75 m in direction of travel, stop within 0.5 m
        (zones people_slow, people_stop: ahead driving forward, behind reversing, round the turn in place).
    So it limits every velocity source as lidar zones do (Nav2, docking, Foxglove, keyboard)
        and docking's toggle switches it off with the rest.
Fail-safe: cloud is published only while every object topic has sent a message within topic_timeout
    (2s removes 77% of front ZED's detection pauses, and dead camera still stops base ~3s after its last message)
    (ZED wrapper publishes a list each frame, empty or not);
    if a ZED or its detection stops, cloud stops and collision monitor's source timeout stops base.
Arms: when a person or animal comes within stop_distance of robot's outline in front or at the sides (arms reach
    forward and sideways, not behind the back bar), skills/stop_skill (skill runner) is called once; runner ends run
    and glides arms home slowly.
    Rear detections don't count for the arms (stop_arms_rear: false).
    Status and driving zones still count them.
    (A hold-in-place pause would need the runner.)
TF: each camera's transform to base_frame is looked up once and cached (ZEDs are fixed to base):
    the listener, which decodes all of /tf (~0.8 core in Python),
    runs only until every camera is cached (cache_tf: false for a camera on a moving mount).
Rear detection pause: while docked, nav_skills switches rear ZED's detection off and latches
    safety/rear_detection_paused; a silent pausable topic then reads "hold: rear detection paused (docked)"
    (cloud still withheld, base held) instead of "stop: detection silent".
Planner: safety/people (std_msgs/String, latched):
    "clear", or "slow: person 0.8 m front" / "stop: animal 0.4 m rear", so agent can say it waits until the way is clear.
Distances are to robot's outline (base_footprint: front bar x +0.07, back bar x -0.31, sides y +-0.29),
    same footprint as safety layer 1.
"""
import json
import math
import struct
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

FOOTPRINT = (-0.31, 0.07, -0.29, 0.29)   # x_min, x_max, y_min, y_max in base_footprint


def wanted(label: str, confidence: float, labels: list[str], min_confidence: float) -> bool:
    """Return True for a detection of a wanted class (case ignored: "Person", "PERSON") at min_confidence."""
    return label.strip().lower() in {x.lower() for x in labels} and confidence >= min_confidence


def outline_distance(x: float, y: float, footprint=FOOTPRINT) -> float:
    """Distance (m) from point (x, y) in base_footprint to robot's outline; 0 inside it."""
    x_min, x_max, y_min, y_max = footprint
    dx = max(x_min - x, 0.0, x - x_max)
    dy = max(y_min - y, 0.0, y - y_max)
    return math.hypot(dx, dy)


def side(x: float, y: float, footprint=FOOTPRINT) -> str:
    """Where a point lies relative to robot: front, rear, left, or right (largest overhang wins)."""
    x_min, x_max, y_min, y_max = footprint
    over = {"front": x - x_max, "rear": x_min - x, "left": y - y_max, "right": y_min - y}
    return max(over, key=over.get)


def arm_nearest(found, rear: bool = False):
    """Nearest (distance, label, side) the arm stop counts: rear ones only if rear (arms can't reach behind)."""
    return min((f for f in found if rear or f[2] != "rear"), default=None)


def zone(distance: float, stop_distance: float, slow_distance: float) -> str:
    """stop, slow, or clear for a distance to robot's outline."""
    if distance <= stop_distance:
        return "stop"
    elif distance <= slow_distance:
        return "slow"
    return "clear"


def disc(x: float, y: float, radius: float = 0.15, n: int = 8, z: float = 0.5) -> list[tuple[float, float, float]]:
    """Centre plus n points on a circle: enough points for collision monitor's min_points per detection."""
    return [(x, y, z)] + [(x + radius * math.cos(2 * math.pi * k / n), y + radius * math.sin(2 * math.pi * k / n), z)
                          for k in range(n)]


def transform_xy(transform, position) -> tuple[float, float]:
    """(x, y) of a 3-vector position after a geometry_msgs Transform (rotation by quaternion, then translation)."""
    q, t = transform.rotation, transform.translation
    px, py, pz = (float(v) for v in position[:3])
    # rotate v by q: v + 2w (q x v) + 2 q x (q x v)
    cx, cy, cz = q.y * pz - q.z * py, q.z * px - q.x * pz, q.x * py - q.y * px
    ccx, ccy = q.y * cz - q.z * cy, q.z * cx - q.x * cz
    return px + 2 * (q.w * cx + ccx) + t.x, py + 2 * (q.w * cy + ccy) + t.y


def cloud_msg(points: list[tuple[float, float, float]], frame: str, stamp) -> PointCloud2:
    """Unorganized xyz float32 cloud."""
    msg = PointCloud2()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
    msg.is_bigendian, msg.point_step, msg.is_dense = False, 12, True
    msg.row_step = 12 * len(points)
    msg.data = b"".join(struct.pack("<fff", *p) for p in points)
    return msg


class PeopleGuard(Node):
    def __init__(self):
        super().__init__("people_guard")
        self.declare_parameter("object_topics", ["/zed_front/zed_node/obj_det/objects",
                                                 "/zed_rear/zed_node/obj_det/objects"])
        self.declare_parameter("labels", ["Person", "Animal"])
        self.declare_parameter("min_confidence", 50.0)
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("cloud_topic", "people_points")
        self.declare_parameter("publish_rate", 10.0)
        self.declare_parameter("topic_timeout", 2.0)       # s: a silent object topic stops cloud (fail-safe)
        self.declare_parameter("max_age", 0.5)             # s: detections older than this are dropped
        self.declare_parameter("stop_distance", 0.5)       # m to outline: arms stopped, status "stop"
        self.declare_parameter("slow_distance", 0.75)      # m to outline: status "slow" (as people_slow zone)
        self.declare_parameter("stop_arms", True)
        self.declare_parameter("stop_arms_rear", False)    # rear detections stop arms too (off: they can't reach)
        self.declare_parameter("cache_tf", True)           # camera -> base_frame looked up once (fixed mounts)
        self.declare_parameter("pausable_topics", ["/zed_rear/zed_node/obj_det/objects"])   # paused while docked
        p = {n: self.get_parameter(n).value for n in ("labels", "min_confidence", "base_frame", "topic_timeout",
                                                      "max_age", "stop_distance", "slow_distance", "stop_arms",
                                                      "stop_arms_rear", "cache_tf", "pausable_topics")}
        self.p = p
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)   # off once every camera's transform is cached
        self.cached_tf = {}                                # camera frame -> transform to base_frame
        self.topic_frame = {}                              # object topic -> its camera frame
        self.paused = False                                # rear detection paused by nav_skills (docked)
        cb = ReentrantCallbackGroup()
        from zed_msgs.msg import ObjectsStamped          # here, so the geometry above tests without zed_msgs
        self.last_heard = {}                               # topic -> monotonic time of last message
        self.detections = {}                               # topic -> [(time, x, y, label)] in base_frame
        
        for topic in self.get_parameter("object_topics").value:
            self.last_heard[topic] = None
            self.create_subscription(ObjectsStamped, topic, lambda m, t=topic: self.on_objects(t, m), 10,
                                     callback_group=cb)
        
        self.cloud_pub = self.create_publisher(PointCloud2, self.get_parameter("cloud_topic").value, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, "safety/people", latched)
        self.create_subscription(Bool, "safety/rear_detection_paused", self.on_paused, latched, callback_group=cb)
        self.stop_skill = self.create_client(Trigger, "skills/stop_skill", callback_group=cb)
        self.status, self.was_stop, self.silent_logged = None, False, False
        self.create_timer(1.0 / self.get_parameter("publish_rate").value, self.tick, callback_group=cb)
        self.get_logger().info(f"watching {list(self.last_heard)} for {p['labels']}")

    def on_paused(self, msg: Bool) -> None:
        self.paused = msg.data

    def camera_tf(self, topic: str, frame: str):
        """Transform camera frame -> base_frame: cached after first lookup; None while TF isn't there yet."""
        self.topic_frame[topic] = frame
        if frame in self.cached_tf:
            return self.cached_tf[frame]
        if self.listener is None:
            self.listener = TransformListener(self.tf, self)
        try:
            tr = self.tf.lookup_transform(self.p["base_frame"], frame, Time(), timeout=Duration(seconds=0.05))
        except Exception as exc:  # noqa: BLE001 - no TF yet
            self.get_logger().warn(f"no TF {frame} -> {self.p['base_frame']}: {exc}", throttle_duration_sec=5.0)
            return None
        if self.p["cache_tf"]:
            self.cached_tf[frame] = tr
            if (len(self.topic_frame) == len(self.last_heard)
                    and all(f in self.cached_tf for f in self.topic_frame.values())):
                self.listener.unregister()
                self.listener = None
                self.get_logger().info(f"camera transforms cached ({', '.join(self.cached_tf)}): TF listener off")
        return tr

    def on_objects(self, topic, msg):
        self.last_heard[topic] = time.monotonic()
        tr = self.camera_tf(topic, msg.header.frame_id)
        kept = []
        for obj in msg.objects:
            if not wanted(obj.label, obj.confidence, self.p["labels"], self.p["min_confidence"]):
                continue
            if tr is None:                                 # no TF yet: can't place it, so treat topic as silent
                self.last_heard[topic] = None
                return
            x, y = transform_xy(tr.transform, obj.position)
            kept.append((time.monotonic(), x, y, obj.label.strip().lower()))
        # an empty frame keeps last detections until they're max_age old (tick drops them):
        #   per-frame detection (no tracking) misses a person in some frames;
        #   one copy each, so min_points still means about half inside
        if kept:
            self.detections[topic] = kept

    def tick(self):
        now = time.monotonic()
        silent = [t for t, heard in self.last_heard.items()
                  if heard is None or now - heard > self.p["topic_timeout"]]
        if silent and self.paused and all(t in self.p["pausable_topics"] for t in silent):
            self.publish_status("hold: rear detection paused (docked)")   # still no cloud: base held
            return
        if silent:                                         # no cloud: collision monitor's source timeout stops base
            if not self.silent_logged:
                self.get_logger().warn(f"no detections from {silent}: base held by collision monitor")
                self.silent_logged = True
            self.publish_status("stop: detection silent (" + ", ".join(t.split("/")[1] for t in silent) + ")")
            return
        
        self.silent_logged = False
        recent = [d for dets in self.detections.values() for d in dets if now - d[0] <= self.p["max_age"]]
        points = [pt for _, x, y, _ in recent for pt in disc(x, y)]
        self.cloud_pub.publish(cloud_msg(points, self.p["base_frame"], self.get_clock().now().to_msg()))
        found = [(outline_distance(x, y), label, side(x, y)) for _, x, y, label in recent]
        nearest = min(found, default=None)
        if nearest is None:
            self.publish_status("clear")
        else:
            dist, label, where = nearest
            z = zone(dist, self.p["stop_distance"], self.p["slow_distance"])
            self.publish_status("clear" if z == "clear" else f"{z}: {label} {dist:.1f} m {where}")
        
        arm = arm_nearest(found, self.p["stop_arms_rear"])
        arm_stop = arm is not None and zone(arm[0], self.p["stop_distance"], self.p["slow_distance"]) == "stop"
        if arm_stop and not self.was_stop and self.p["stop_arms"] and self.stop_skill.service_is_ready():
            dist, label, where = arm
            self.stop_skill.call_async(Trigger.Request())
            self.get_logger().info(f"{label} {dist:.2f} m {where}: skill stopped")
        
        self.was_stop = arm_stop

    def publish_status(self, text):
        if text != self.status:
            self.status = text
            self.status_pub.publish(String(data=text))
            self.get_logger().info(json.dumps({"people": text}))


def main(args=None):
    rclpy.init(args=args)
    node = PeopleGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
