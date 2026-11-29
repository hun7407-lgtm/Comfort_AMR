#!/usr/bin/env python3
"""AMR-AMR awareness: every AMR sees the other AMRs' footprints.

    (started by scripts/nav2_bringup.launch.py when `fleet_awareness.enabled`)

Why. The AMR's LiDAR (Unitree L1 profile, configs/common.yaml) only looks
upward (+1.9 to +86 deg from 0.31 m), so another AMR, whose body is lower,
gives no returns: it is missing from the costmap, DWB plans into it and
collision_monitor never reacts (measured: quick_upper_s1011 r1.60, AMR1 drove
into a1's rear). This node stands in for a fleet server that shares positions.

What, per robot r (AMR1 = no namespace, then every Nav2 fleet AMR):
  <ns>/fleet_mask + <ns>/fleet_filter_info  OccupancyGrid for a THIRD
      nav2_costmap_2d::KeepoutFilter (after comfort_filter / traffic_filter):
      every OTHER AMR's footprint rectangle grown by `margin_m`, value 100
      (lethal). r's own footprint is never painted into r's own mask.
  <ns>/fleet_cloud  PointCloud2 (map frame) on the outline of the same
      rectangles, an extra collision_monitor source, so the physical safety
      layer stops for another AMR as it does for anything the LiDAR sees.
      Added, never replacing the scan source.

Poses: TF map -> <ns>/base_footprint (the simulator's ground truth; no AMCL in
this project), polled at `rate_hz` on the sim clock. Nav2 code is untouched:
only standard KeepoutFilter / collision_monitor parameters are added
(scripts/generate_nav2_params.py).
"""

from __future__ import annotations

import argparse
import array
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from comfort_core import load_config, nav2_map, nav2_tuning, resolve_path  # noqa: E402
from comfort_core.mapgrid import read_map_geometry  # noqa: E402


def rect_corners(x, y, yaw, hl, hw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def paint_rect(data, geom, pose, hl, hw, value=100):
    w, h, res = geom["width"], geom["height"], geom["resolution"]
    ox, oy = geom["origin"][0], geom["origin"][1]
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    r = math.hypot(hl, hw)
    i0, i1 = max(0, int((x - r - ox) / res)), min(w - 1, int((x + r - ox) / res) + 1)
    j0, j1 = max(0, int((y - r - oy) / res)), min(h - 1, int((y + r - oy) / res) + 1)
    for j in range(j0, j1 + 1):
        cy = oy + (j + 0.5) * res - y
        for i in range(i0, i1 + 1):
            cx = ox + (i + 0.5) * res - x
            a, b = c * cx + s * cy, -s * cx + c * cy
            if abs(a) <= hl and abs(b) <= hw:
                data[j * w + i] = value


def outline(pose, hl, hw, step=0.05):
    pts = []
    cs = rect_corners(*pose, hl, hw)
    for k in range(4):
        (x1, y1), (x2, y2) = cs[k], cs[(k + 1) % 4]
        n = max(1, int(math.hypot(x2 - x1, y2 - y1) / step))
        pts += [(x1 + (x2 - x1) * t / n, y1 + (y2 - y1) * t / n) for t in range(n)]
    return pts


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--config", default="configs/common.yaml")
    ap.add_argument("--scenario", default=None)
    args, _ = ap.parse_known_args()
    cfg = load_config(scenario=args.scenario, common_path=args.config)
    fa = cfg.get("fleet_awareness", {}) or {}
    margin = float(fa.get("margin_m", 0.10))
    rate = float(fa.get("rate_hz", 10.0))
    mask_name = str(fa.get("mask_topic", "fleet_mask"))
    info_name = str(fa.get("info_topic", "fleet_filter_info"))
    cloud_name = str(fa.get("cloud_topic", "fleet_cloud"))
    hl, hw = nav2_tuning.half_extents(cfg)
    hl, hw = hl + margin, hw + margin
    geom = read_map_geometry(resolve_path(nav2_map(cfg)))
    base_frame = cfg["ros"]["frames"]["base"]

    robots = [""]
    fleet = cfg.get("fleet", {})
    if fleet.get("enabled", False) and fleet.get("driver", "scripted") == "nav2":
        robots += [n for n, s in sorted(fleet.get("amrs", {}).items()) if s.get("enabled", True)]

    import rclpy
    from nav2_msgs.msg import CostmapFilterInfo
    from nav_msgs.msg import OccupancyGrid
    from rclpy.duration import Duration
    from rclpy.node import Node
    from sensor_msgs_py import point_cloud2
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Header
    from tf2_ros import Buffer, TransformListener
    from comfort_publisher import LATCHED, FILTER_TYPE_KEEPOUT  # noqa: E402

    class FleetAwareness(Node):
        def __init__(self):
            super().__init__("fleet_awareness")
            self.pubs = {}
            for r in robots:
                ns = f"/{r}" if r else ""
                mask_topic = f"{ns}/{mask_name}"
                mask_pub = self.create_publisher(OccupancyGrid, mask_topic, LATCHED)
                info_pub = self.create_publisher(CostmapFilterInfo, f"{ns}/{info_name}", LATCHED)
                cloud_pub = self.create_publisher(PointCloud2, f"{ns}/{cloud_name}", 10)
                info = CostmapFilterInfo()
                info.header.frame_id = "map"
                info.header.stamp = self.get_clock().now().to_msg()
                info.type = FILTER_TYPE_KEEPOUT
                info.filter_mask_topic = mask_topic
                info.base = 0.0
                info.multiplier = 1.0
                info_pub.publish(info)
                self.pubs[r] = (mask_pub, info_pub, cloud_pub)
                self.get_logger().info(f"fleet mask for {r or 'AMR1'} on {mask_topic} "
                                       f"(others' footprint {2*hl:.2f} x {2*hw:.2f} m, lethal)")
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            self.n = 0
            # Last poses each robot's mask was drawn from. The full-map mask
            # goes to two costmaps per robot, so it is re-sent only when
            # another AMR moved >= 0.02 m or turned >= 1 deg (first version
            # sent it at rate_hz always; Nav2 loops then missed their rate).
            self.drawn = {r: None for r in robots}
            self.create_timer(1.0 / rate, self.poll)

        def pose(self, r):
            frame = f"{r}/{base_frame}" if r else base_frame
            try:
                t = self.tf.lookup_transform("map", frame, rclpy.time.Time(), timeout=Duration(seconds=0.0))
            except Exception:
                return None
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return (t.transform.translation.x, t.transform.translation.y, yaw)

        def poll(self):
            poses = {r: self.pose(r) for r in robots}
            stamp = self.get_clock().now().to_msg()
            for r in robots:
                others = {o: p for o, p in poses.items() if o != r and p is not None}
                prev = self.drawn[r]
                changed = prev is None or set(prev) != set(others) or any(
                    math.hypot(p[0] - prev[o][0], p[1] - prev[o][1]) >= 0.02
                    or abs(math.remainder(p[2] - prev[o][2], 2 * math.pi)) >= math.radians(1.0)
                    for o, p in others.items())
                pts = [(x, y, z) for p in others.values() for x, y in outline(p, hl, hw) for z in (0.15, 0.30)]
                if changed:
                    data = bytearray(geom["width"] * geom["height"])
                    for p in others.values():
                        paint_rect(data, geom, p, hl, hw)
                    grid = OccupancyGrid()
                    grid.header.frame_id = "map"
                    grid.header.stamp = stamp
                    grid.info.resolution = geom["resolution"]
                    grid.info.width = geom["width"]
                    grid.info.height = geom["height"]
                    grid.info.origin.position.x = geom["origin"][0]
                    grid.info.origin.position.y = geom["origin"][1]
                    grid.info.origin.orientation.w = 1.0
                    grid.data = array.array("b", bytes(data))
                    self.pubs[r][0].publish(grid)
                    self.drawn[r] = others
                hdr = Header()
                hdr.frame_id = "map"
                hdr.stamp = stamp
                self.pubs[r][2].publish(point_cloud2.create_cloud_xyz32(hdr, pts))
            if self.n == 0 or self.n % int(rate * 10) == 0:
                self.get_logger().info("poses " + ", ".join(
                    f"{r or 'AMR1'}=" + (f"({p[0]:.2f},{p[1]:.2f})" if p else "none") for r, p in poses.items()))
            self.n += 1

    rclpy.init(args=sys.argv)
    node = FleetAwareness()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
