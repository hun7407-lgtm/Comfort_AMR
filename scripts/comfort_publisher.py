#!/usr/bin/env python3
"""Publish the Comfort Space to Nav2 as a costmap filter mask.

Runs in the SYSTEM Python with ROS 2 Jazzy. No omni, no pxr.

Why a mask and not fake LiDAR points
------------------------------------
Injecting points into the obstacle layer was the obvious alternative and
it does not work. Measured in this project: a LiDAR only ever sees the
near face of a person, the far side stays unobserved, and because the
static map declares that ground free, the costmap leaves a hole exactly
where the person is standing. A Comfort Space delivered that way loses
its far half. Points also land as LETHAL and then get inflated again, so
the effective radius stops matching the configured one.

A filter mask is drawn analytically from the human's position, so the
whole circle is present, occluded or not, and the value written is the
cost that results. See docs/NAV2.md section 8.

The mask is a high but finite cost, never lethal. The Comfort Space is
expensive to cross, not impossible. What stops the AMR from crossing it
is scripts/comfort_gate.py, which is a separate policy decision.

    ./scripts/run_comfort.sh --scenario b2
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np
import rclpy
import yaml
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool, Float32MultiArray, MultiArrayDimension, String
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from comfort_core import load_config, nav2_map, resolve_path
from comfort_core.mapgrid import read_map_geometry  # noqa: F401  (also used by traffic_rule)
from comfort_core.comfort_space import (HeadingResolver, make_policy, robot_grow,
                                        shapes as build_shapes)
from comfort_core.evasion import Person, predicted_sweep, snap_to_corridor
from comfort_core.human_state import make_state_provider
from detection_tracker import DetectionTracker
from human_tracker import HumanTracker

# KeepoutFilter's type code.
FILTER_TYPE_KEEPOUT = 0

# Both topics must be latched: Nav2's filter subscribes once, at
# activation, and will never see a volatile message published before it
# was ready.
LATCHED = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
)


class ComfortPublisher(Node):
    def __init__(self, cfg, geometry, mask_topic: str, info_topic: str):
        super().__init__("comfort_space_publisher")
        self.cfg = cfg
        self.geom = geometry

        cs = cfg["comfort_space"]
        self.mask_value = int(cs["costmap"]["mask_value"])
        self.buffer_width = float(cs["costmap"].get("buffer_width", 0.0))
        self.buffer_value = int(cs["costmap"].get("buffer_value", 0))
        if not 0 <= self.mask_value < 100:
            raise ValueError(
                f"comfort_space.costmap.mask_value is {self.mask_value}; must be "
                "0..99. 100 makes the Comfort Space a lethal obstacle, which "
                "this study deliberately avoids.")
        # Opt-in exception (quick_lethal_s1011, 2026-11-29, user request):
        # `comfort_space.costmap.lethal: true` paints the Comfort Space as
        # 100 (lethal, impassable) while mask_value stays as configured, so
        # the DWB critic scales derived from mask_value
        # (comfort_core/nav2_tuning.py) do not change. Default false.
        self.lethal = bool(cs["costmap"].get("lethal", False))
        self.paint_value = 100 if self.lethal else self.mask_value

        self.provider = make_state_provider(cfg)
        self.policy = make_policy(cfg)
        # Which way each person's space points. Stateful: it holds a
        # walker's last believable travel direction so the shape does
        # not spin as they come to a stop.
        self.headings = HeadingResolver(cfg, self.policy)
        # Where the humans actually are, which is not the same as where
        # the config put them once one of them starts walking.
        # Where the people in the control loop come from.
        #
        #   tf     the true poses out of the simulator. Every Comfort
        #          Space is then placed perfectly, which isolates the
        #          policy from the perception and is the right setting
        #          for comparing B1, B2 and B3 as policies.
        #   lidar  the robot's own detections off /comfort_detections.
        #          Nothing in the loop then knows more than the robot
        #          does, which is the setting that says whether a
        #          policy survives being run on a real machine.
        #
        # The measurement path in nav2_goal always uses the true poses,
        # whichever this is: a study that measured its own intrusions
        # through its own perception could not tell a policy that keeps
        # its distance from one that fails to notice it did not.
        source = str(cfg.get("perception", {}).get("source", "tf"))
        if source == "lidar":
            if str(cfg.get("humans", {}).get("state_source")) != "sensor":
                raise ValueError(
                    "perception.source is 'lidar', so humans.state_source "
                    "must be 'sensor': a detection carries a track number, "
                    "not a config name, and the declared states cannot be "
                    "looked up for it. Setting one without the other would "
                    "silently feed the policy the true states for people "
                    "the robot has not even seen.")
            self.tracker = DetectionTracker(self, cfg)
            self.get_logger().info(
                "people come from the LiDAR (/comfort_detections)")
        elif source == "tf":
            self.tracker = HumanTracker(self, cfg)
        else:
            raise ValueError(f"perception.source is {source!r}; "
                             "expected 'tf' or 'lidar'")
        self.speed_threshold = float(cs.get("moving_speed_threshold", 0.15))
        self._mute_ticks = 0
        self._reported_states: dict = {}

        self.mask_pub = self.create_publisher(OccupancyGrid, mask_topic, LATCHED)
        # The circles the yield gate has to respect, as a flat
        # [x, y, radius, x, y, radius, ...] array.
        #
        # The gate used to read /tf itself. Subscribing to a 60 Hz
        # transform stream inside the node that sits in the velocity path
        # slowed its callback enough to make Nav2 stutter, and a B3 that
        # reached the goal started deadlocking. One node does the
        # tracking; the gate gets a small message at a modest rate.
        self.circle_pub = self.create_publisher(
            Float32MultiArray, "/comfort_shapes", 10)
        # True while anybody is actually walking.
        #
        # A robot waiting for a person to cross in front of it is not
        # deadlocked; the situation resolves by itself in a few seconds.
        # Counting that wait as a deadlock would label correct yielding
        # as a failure, which is precisely the outcome this study is
        # trying to measure. The trial holds its no-progress timer while
        # this is true.
        self.moving_pub = self.create_publisher(Bool, "/comfort_humans_moving", 10)
        self.state_log_pub = self.create_publisher(String, "/comfort_state_log", 10)
        self.info_pub = self.create_publisher(CostmapFilterInfo, info_topic, LATCHED)

        info = CostmapFilterInfo()
        info.header.frame_id = "map"
        info.header.stamp = self.get_clock().now().to_msg()
        info.type = FILTER_TYPE_KEEPOUT
        info.filter_mask_topic = mask_topic
        # cost = base + multiplier * mask_value, then scaled to 0..254.
        info.base = 0.0
        info.multiplier = 1.0
        self.info_pub.publish(info)

        # Where each walker's Comfort Space is about to be. See
        # paint_prediction.
        pr = cs["costmap"].get("predict", {})
        self.predict = bool(pr.get("enabled", False))
        self.predict_horizon = float(pr.get("horizon_seconds", 4.0))
        self.predict_step = float(pr.get("step_seconds", 0.25))
        self.predict_near = int(pr.get("value_near", 90))
        self.predict_far = int(pr.get("value_far", 40))
        self.snap_deg = float(cs["yield"].get("evade", {}).get("corridor_heading_snap_deg", 15.0))
        if not (0 <= self.predict_far <= self.predict_near < self.mask_value):
            raise ValueError("comfort_space.costmap.predict values must satisfy "
                             "0 <= value_far <= value_near < mask_value")

        rate = float(cs["costmap"].get("publish_rate_hz", 2.0))
        self.timer = self.create_timer(1.0 / max(rate, 0.1), self.publish_mask)
        self.published = 0

    def build_mask(self) -> OccupancyGrid:
        g = self.geom
        w, h, res = g["width"], g["height"], g["resolution"]
        ox, oy, _ = g["origin"]

        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = res
        grid.info.width = w
        grid.info.height = h
        grid.info.origin.position.x = ox
        grid.info.origin.position.y = oy
        grid.info.origin.orientation.w = 1.0

        data = bytearray(w * h)  # 0 everywhere, meaning no extra cost

        shapes = self.current_shapes()

        def paint_shape(shape, value: int) -> None:
            """Fill one Comfort Space, never lowering a higher cell.

            Rows are filled by solving the shape for its y band at each
            column, so an ellipse costs no more than a circle and the
            painted edge lands exactly where the geometry says it does.
            """
            if value <= 0:
                return
            reach = shape.bounding_radius
            c0 = max(int((shape.x - reach - ox) / res), 0)
            c1 = min(int((shape.x + reach - ox) / res) + 1, w)
            for col in range(c0, c1):
                wx = ox + (col + 0.5) * res
                span = shape.y_span_at(wx)
                if span is None:
                    continue
                lo = max(int((span[0] - oy) / res), 0)
                hi = min(int((span[1] - oy) / res) + 1, h)
                for row in range(lo, hi):
                    index = row * w + col
                    if data[index] < value:
                        data[index] = value

        if self.predict:
            self.paint_prediction(data, shapes)

        # Buffer first, then the Comfort Space over the top of it, so the
        # boundary keeps the full value and only the outside is softened.
        for shape in shapes:
            paint_shape(shape.grown(self.buffer_width), self.buffer_value)
        for shape in shapes:
            paint_shape(shape, self.paint_value)

        grid.data = list(data)
        return grid

    def paint_prediction(self, data: bytearray, shapes) -> None:
        """Paint where each walker's Comfort Space will be, fading with time.

        The same straight-line sweep the yield gate uses to choose where to
        wait (comfort_core.evasion.predicted_sweep), so the planner and the
        gate act on one prediction. Painted weaker the further ahead it
        is, and always below the Comfort Space itself: it steers the
        planner toward the side the walker is not coming down, early,
        without turning the corridor into a wall.

        Only people measured as walking get a prediction, so a scene of
        standing people is unaffected.
        """
        g = self.geom
        w, h, res = g["width"], g["height"], g["resolution"]
        ox, oy, _ = g["origin"]
        grid = np.frombuffer(data, dtype=np.uint8).reshape(h, w)
        speeds = self.tracker.speeds()
        for shape in shapes:
            speed = speeds.get(shape.key, 0.0)
            if speed < self.speed_threshold:
                continue
            person = snap_to_corridor(Person(shape.key, shape.x, shape.y,
                                             shape.heading, speed), self.snap_deg)
            sweep = predicted_sweep(person, shape.along, shape.across,
                                    self.predict_horizon, self.predict_step,
                                    shape.center_offset_along)
            for t, future in sweep[1:]:
                frac = t / max(self.predict_horizon, 1e-6)
                value = int(round(self.predict_near
                                  - (self.predict_near - self.predict_far) * frac))
                # bounding_radius measures from the PERSON, so the
                # window is valid for an offset shape too; the inside
                # test below has to use the ellipse's own centre.
                reach = future.bounding_radius
                fx, fy = future.centre
                c0 = max(int((future.x - reach - ox) / res), 0)
                c1 = min(int((future.x + reach - ox) / res) + 1, w)
                r0 = max(int((future.y - reach - oy) / res), 0)
                r1 = min(int((future.y + reach - oy) / res) + 1, h)
                if c0 >= c1 or r0 >= r1:
                    continue
                xs = ox + (np.arange(c0, c1) + 0.5) * res - fx
                ys = oy + (np.arange(r0, r1) + 0.5) * res - fy
                X, Y = np.meshgrid(xs, ys)
                c, s = np.cos(future.heading), np.sin(future.heading)
                u = X * c + Y * s
                v = -X * s + Y * c
                inside = (u / future.along) ** 2 + (v / future.across) ** 2 <= 1.0
                window = grid[r0:r1, c0:c1]
                np.maximum(window, np.where(inside, value, 0).astype(np.uint8), out=window)

    def current_shapes(self):
        """The Comfort Spaces as they are right now.

        Positions and headings come from /tf, and a person the config
        calls `moving` is treated as stationary once they actually stop.
        That is what makes the walker's Comfort Space shrink when they
        arrive, which under the state-adaptive policy is what opens the
        corridor.
        """
        speeds = self.tracker.speeds()
        # With state_source: sensor the provider works the states out
        # from positions, speeds and the map, so it has to be given the
        # observations before it is asked. The ground-truth provider
        # has nothing to update and says so by not having the method.
        if hasattr(self.provider, "update"):
            self.provider.update(self.tracker.positions(), speeds,
                                 self.get_clock().now().nanoseconds * 1e-9)
        declared = self.provider.states()
        observed = self.tracker.observed_states(declared, self.speed_threshold)
        self._declared, self._observed = dict(declared), dict(observed)
        if observed != self._reported_states:
            changed = {k: v for k, v in observed.items()
                       if self._reported_states.get(k) != v}
            if self._reported_states:
                self.get_logger().info(f"human state changed: {changed}")
            self._reported_states = dict(observed)

        # The declared states are handed to the policy, not the observed
        # ones. A person's state does not stop being `moving` because
        # they paused; what changes is their speed, and the policy is
        # what decides how much that shrinks their Comfort Space.
        if getattr(self.policy, "uses_positions", False):
            # b3o_selection: the size depends on WHERE the person stands
            # (the spot's navigation bound), so it needs the positions.
            axes = self.policy.axes(declared, speeds, positions=self.tracker.positions())
        else:
            axes = self.policy.axes(declared, speeds)
        headings = self.headings.resolve(declared, self.tracker.headings(),
                                         speeds)
        return build_shapes(self.cfg, axes, self.tracker.positions(),
                            headings, robot_grow(self.cfg))

    def warn_if_mute(self, shapes) -> None:
        """Shout if the policy has people and yet no Comfort Spaces.

        A policy that produces nothing is indistinguishable from B1
        from the outside: the robot drives straight past everybody and
        every number in the summary looks ordinary except a yield time
        of zero. It happened for real -- the detections are named `p1`
        and the shape builder was iterating the config's `w1`, so
        twelve B2 and B3 trials silently ran as B1 -- and the only way
        to catch it from inside the node is to notice the combination.
        """
        if not self.policy.gives_space():
            return
        if shapes or not self.tracker.positions():
            self._mute_ticks = 0
            return
        self._mute_ticks += 1
        if self._mute_ticks in (10, 100, 1000):
            self.get_logger().error(
                f"{len(self.tracker.positions())} people are being tracked "
                f"and the policy is producing NO Comfort Spaces "
                f"({self._mute_ticks} ticks running). The scenario is "
                f"running as if it were B1. Keys: tracked "
                f"{sorted(self.tracker.positions())[:4]}, states "
                f"{sorted(self.provider.states())[:4]}")

    # Numbers per person on /comfort_shapes, in order:
    #
    #   x, y, along, across, heading, speed, center_offset_along
    #
    # The gate needs the speed to tell a walker it must step aside for
    # from a person standing still, whom it simply waits for, and the
    # offset because a Comfort Space is not necessarily centred on the
    # person it belongs to.
    #
    # The count is declared in layout.dim rather than assumed, because
    # a flat array divides evenly by six AND by seven whenever there are
    # a multiple of six people -- a publisher and a gate that disagreed
    # about the stride would not fail, they would quietly read one
    # person's `across` as the next one's `x`. A gate that finds no dim
    # falls back to six and reads an older publisher correctly.
    SHAPE_STRIDE = 7

    def publish_shapes(self, shapes) -> None:
        speeds = self.tracker.speeds()
        msg = Float32MultiArray()
        flat = []
        for shape in shapes:
            flat.extend([shape.x, shape.y, shape.along, shape.across,
                         shape.heading, speeds.get(shape.key, 0.0),
                         shape.center_offset_along])
        dim = MultiArrayDimension()
        dim.label = "per_person"
        dim.size = self.SHAPE_STRIDE
        dim.stride = self.SHAPE_STRIDE
        msg.layout.dim = [dim]
        msg.data = flat
        self.circle_pub.publish(msg)

    def publish_state_log(self, shapes) -> None:
        """Every person's state and Comfort Space, for the trial log.

        One JSON object on /comfort_state_log per mask update:
        {key: {s: declared state, o: observed state, x, y, h: heading,
        v: speed, F/S/R: front/side/rear extent of the person's OWN space
        (the planner's copy minus the robot half-width), off}}. Read by
        scripts/trial_logger.py; nothing in the control loop uses it.
        """
        grow = robot_grow(self.cfg)
        speeds = self.tracker.speeds()
        by_key = {sh.key: sh for sh in shapes}
        out = {}
        for key, (x, y) in self.tracker.positions().items():
            row = {"s": getattr(self, "_declared", {}).get(key),
                   "o": getattr(self, "_observed", {}).get(key),
                   "x": round(float(x), 3), "y": round(float(y), 3),
                   "v": round(float(speeds.get(key, 0.0)), 3)}
            sh = by_key.get(key)
            if sh is not None:
                f, sd, r = sh.extents
                row.update({"h": round(float(sh.heading), 4),
                            "F": round(max(f - grow, 0.0), 3), "S": round(max(sd - grow, 0.0), 3),
                            "R": round(max(r - grow, 0.0), 3)})
            out[key] = row
        msg = String()
        msg.data = json.dumps(out, separators=(",", ":"))
        self.state_log_pub.publish(msg)

    def publish_mask(self) -> None:
        shapes = self.current_shapes()
        grid = self.build_mask()
        self.mask_pub.publish(grid)
        self.publish_shapes(shapes)
        self.publish_state_log(shapes)
        self.warn_if_mute(shapes)

        speeds = self.tracker.speeds()
        flag = Bool()
        flag.data = any(v >= self.speed_threshold for v in speeds.values())
        self.moving_pub.publish(flag)

        if self.published == 0:
            inner = sum(1 for v in grid.data if v == self.paint_value)
            painted = sum(1 for v in grid.data if v)
            self.get_logger().info(
                f"policy={self.policy.name} "
                f"shape={self.cfg['comfort_space'].get('shape', 'circle')} "
                f"states={self._reported_states}")
            self.get_logger().info(
                f"mask {grid.info.width}x{grid.info.height} at "
                f"{grid.info.resolution} m/px, {inner} cells at "
                f"{self.paint_value}{' (lethal)' if self.lethal else ''} plus {painted - inner} buffer cells at "
                f"{self.buffer_value} (buffer {self.buffer_width:.2f} m)")

        # Every few seconds, so a stalled tracker or a Comfort Space that
        # is not following its person shows up in the log instead of
        # having to be inferred from the robot's behaviour.
        if self.published % 8 == 0:
            positions = self.tracker.positions()
            self.get_logger().info(
                "tracked " + "  ".join(
                    f"{k}=({p[0]:+.2f},{p[1]:+.2f}) {speeds.get(k, 0.0):.2f}m/s"
                    for k, p in sorted(positions.items())))

        self.published += 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="configs/common.yaml")
    parser.add_argument("--scenario", default=None, help="b1, b2, b3 or a path")
    parser.add_argument("--map", default=None,
                        help="map yaml; defaults to the one for this scene")
    parser.add_argument("--mask-topic", default="/comfort_mask")
    parser.add_argument("--info-topic", default="/costmap_filter_info")
    args, _ = parser.parse_known_args()

    cfg = load_config(scenario=args.scenario, common_path=args.config)
    if not cfg["comfort_space"]["costmap"].get("enabled", True):
        print("comfort_space.costmap.enabled is false; nothing to publish")
        return 0

    # The mask has to line up with the map Nav2 loaded, pixel for pixel,
    # so it follows the same rule: the factory config gets the factory
    # map without anyone having to pass it twice.
    map_yaml = args.map or nav2_map(cfg)
    geometry = read_map_geometry(resolve_path(map_yaml))

    rclpy.init()
    node = ComfortPublisher(cfg, geometry, args.mask_topic, args.info_topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
