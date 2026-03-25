#!/usr/bin/env python3
"""
Map management tool for NR AMR SLAM.

Usage:
  python3 scripts/map_action.py save  [map_name]
  python3 scripts/map_action.py update <map_name> [x y theta]
  python3 scripts/map_action.py load   <map_name> [x y theta]
  python3 scripts/map_action.py list
"""

import argparse
import datetime
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid
from slam_toolbox.srv import DeserializePoseGraph, Pause, SerializePoseGraph

WORKSPACE_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
MAPS_DIR = os.path.join(WORKSPACE_DIR, "maps")
MAP_TOPIC_TIMEOUT = 15.0  # seconds to wait for /map message
SERVICE_WAIT_TIMEOUT = 15.0  # seconds to wait for a service to appear
SVC_CALL_TIMEOUT = 20.0  # seconds for a ROS service response
POSEGRAPH_EXTENSIONS = {".posegraph", ".data"}
GRID_EXTENSIONS = {".pgm", ".yaml"}
MAP_ARTIFACT_EXTENSIONS = GRID_EXTENSIONS | POSEGRAPH_EXTENSIONS
PAUSE_SERVICE_CANDIDATES = [
    "/slam_toolbox/pause_new_measurements",
    "/pause_new_measurements",
]
SERIALIZE_SERVICE_CANDIDATES = [
    "/slam_toolbox/serialize_pose_graph",
    "/slam_toolbox/serialize_map",
    "/serialize_pose_graph",
    "/serialize_map",
]
DESERIALIZE_SERVICE_CANDIDATES = [
    "/slam_toolbox/deserialize_pose_graph",
    "/slam_toolbox/deserialize_map",
    "/deserialize_pose_graph",
    "/deserialize_map",
]


class MapActionNode(Node):
    def __init__(self):
        super().__init__("map_action")

    def get_map(self):
        """Subscribe to /map with TRANSIENT_LOCAL QoS and return the OccupancyGrid message."""
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1,
        )
        grid = [None]

        def callback(msg):
            grid[0] = msg

        sub = self.create_subscription(OccupancyGrid, "/map", callback, qos)
        deadline = time.time() + MAP_TOPIC_TIMEOUT
        try:
            while grid[0] is None and time.time() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
        except KeyboardInterrupt:
            pass
        self.destroy_subscription(sub)
        return grid[0]

    @staticmethod
    def service_type_name(srv_type):
        package, interface_kind = srv_type.__module__.split(".")[:2]
        return f"{package}/{interface_kind}/{srv_type.__name__}"

    @staticmethod
    def basename(service_name):
        return service_name.rsplit("/", 1)[-1]

    def ordered_service_candidates(self, srv_type, service_names):
        candidates = list(dict.fromkeys(service_names))
        expected_type = self.service_type_name(srv_type)
        try:
            graph_services = list(self.get_service_names_and_types())
        except Exception as exc:
            print(f"[svc] Warning: could not inspect ROS graph for {expected_type}: {exc}")
            return candidates

        typed_services = {
            name for name, types in graph_services
            if expected_type in types
        }
        if not typed_services:
            return candidates

        ordered = []
        for candidate in candidates:
            if candidate in typed_services:
                ordered.append(candidate)

        for candidate in candidates:
            basename = self.basename(candidate)
            matches = sorted(
                name for name in typed_services
                if self.basename(name) == basename and name not in ordered
            )
            ordered.extend(matches)

        ordered.extend(name for name in candidates if name not in ordered)
        return ordered

    def log_available_services(self, srv_type, attempted_names):
        expected_type = self.service_type_name(srv_type)
        try:
            graph_services = list(self.get_service_names_and_types())
        except Exception:
            return

        matches = sorted(
            name for name, types in graph_services
            if expected_type in types
        )
        if matches:
            print(f"[svc] Available {expected_type} services: {', '.join(matches)}")
            return

        attempted_basenames = {self.basename(name) for name in attempted_names}
        fuzzy_matches = sorted(
            name for name, _types in graph_services
            if self.basename(name) in attempted_basenames
        )
        if fuzzy_matches:
            print(f"[svc] Related service names on the graph: {', '.join(fuzzy_matches)}")

    def call_service(self, service_names, srv_type, request, timeout=SVC_CALL_TIMEOUT):
        ordered_names = self.ordered_service_candidates(srv_type, service_names)
        per_service_wait = max(2.0, SERVICE_WAIT_TIMEOUT / max(1, len(ordered_names)))

        for index, service_name in enumerate(ordered_names):
            client = self.create_client(srv_type, service_name)
            try:
                if index > 0:
                    print(f"[svc] Trying fallback service {service_name} ...")
                else:
                    print(f"[svc] Waiting for {service_name} ...")

                if not client.wait_for_service(timeout_sec=per_service_wait):
                    print(f"[svc] ✗ Service not available: {service_name}")
                    continue

                future = client.call_async(request)
                deadline = time.time() + timeout
                while time.time() < deadline and not future.done():
                    rclpy.spin_once(self, timeout_sec=0.1)

                if not future.done():
                    print(f"[svc] ✗ Timed out after {timeout}s: {service_name}")
                    continue

                exc = future.exception()
                if exc is not None:
                    print(f"[svc] ✗ {service_name} failed: {exc}")
                    continue

                if service_name != service_names[0]:
                    print(f"[svc] Using resolved service {service_name}")
                return future.result()
            finally:
                self.destroy_client(client)

        self.log_available_services(srv_type, ordered_names)
        return None

    def toggle_measurement_pause(self):
        response = self.call_service(
            PAUSE_SERVICE_CANDIDATES,
            Pause,
            Pause.Request(),
        )
        if response is None:
            return False
        print(f"[svc] pause_new_measurements -> status={response.status}")
        return True

    def serialize_pose_graph(self, filename):
        request = SerializePoseGraph.Request()
        request.filename = filename
        response = self.call_service(
            SERIALIZE_SERVICE_CANDIDATES,
            SerializePoseGraph,
            request,
        )
        if response is None:
            return None
        print(f"[svc] serialize_pose_graph -> result={response.result}")
        return response

    def deserialize_pose_graph(self, filename, match_type, x, y, theta):
        request = DeserializePoseGraph.Request()
        request.filename = filename
        request.match_type = match_type
        request.initial_pose.x = x
        request.initial_pose.y = y
        request.initial_pose.theta = theta
        response = self.call_service(
            DESERIALIZE_SERVICE_CANDIDATES,
            DeserializePoseGraph,
            request,
        )
        if response is not None:
            print("[svc] deserialize_pose_graph -> success")
        return response


def map_artifacts():
    os.makedirs(MAPS_DIR, exist_ok=True)
    artifacts = {}
    for entry in os.listdir(MAPS_DIR):
        stem, ext = os.path.splitext(entry)
        if ext in MAP_ARTIFACT_EXTENSIONS:
            artifacts.setdefault(stem, set()).add(ext)
    return artifacts


def posegraph_artifacts_exist(map_path):
    return all(os.path.isfile(map_path + ext) for ext in POSEGRAPH_EXTENSIONS)


def incomplete_maps():
    partial = {}
    for stem, exts in map_artifacts().items():
        missing = MAP_ARTIFACT_EXTENSIONS - exts
        if missing:
            partial[stem] = sorted(missing)
    return partial


def existing_maps():
    return sorted(
        stem for stem, exts in map_artifacts().items()
        if POSEGRAPH_EXTENSIONS.issubset(exts)
    )


def write_pgm_yaml(grid, map_path):
    """Write OccupancyGrid to <map_path>.pgm and <map_path>.yaml."""
    info = grid.info
    width, height = info.width, info.height
    resolution = info.resolution
    origin = info.origin

    # Build pixel buffer
    # OccupancyGrid: -1=unknown, 0=free, 1-100=occupied
    # PGM convention (ROS): 0=black(occupied), 205=gray(unknown), 254=white(free)
    pixels = bytearray(width * height)
    for i, val in enumerate(grid.data):
        if val == -1:
            pixels[i] = 205   # unknown
        elif val == 0:
            pixels[i] = 254   # free
        else:
            pixels[i] = max(0, 254 - int(val * 2.54))  # occupied → dark

    pgm_path = map_path + ".pgm"
    yaml_path = map_path + ".yaml"

    # PGM: P5 binary, ROS convention flips rows (origin bottom-left → top-left)
    with open(pgm_path, "wb") as f:
        f.write(f"P5\n{width} {height}\n255\n".encode())
        for row in range(height - 1, -1, -1):
            f.write(pixels[row * width: (row + 1) * width])

    # Compute yaw from origin quaternion
    q = origin.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    ox, oy = origin.position.x, origin.position.y

    with open(yaml_path, "w") as f:
        f.write(
            f"image: {os.path.basename(pgm_path)}\n"
            f"mode: trinary\n"
            f"resolution: {resolution}\n"
            f"origin: [{ox:.6f}, {oy:.6f}, {yaw:.6f}]\n"
            f"negate: 0\n"
            f"occupied_thresh: 0.65\n"
            f"free_thresh: 0.25\n"
        )


def cmd_list(_args, _node):
    maps = existing_maps()
    if maps:
        print("Saved maps:")
        for m in maps:
            print(f"  {m}")
    else:
        print("No saved maps found in", MAPS_DIR)

    partial = incomplete_maps()
    if partial:
        print("\nIncomplete map artifacts detected:")
        for stem, missing in sorted(partial.items()):
            print(f"  {stem}  (missing: {', '.join(missing)})")


def serialize_with_pause_retry(node, map_path):
    response = node.serialize_pose_graph(map_path)
    if response is not None:
        return response

    print("[save] Direct serialize call was unavailable. Retrying after pausing scan intake ...")
    if not node.toggle_measurement_pause():
        print("[save] ✗ Could not toggle slam_toolbox pause state for retry.")
        return None

    try:
        time.sleep(0.5)
        return node.serialize_pose_graph(map_path)
    finally:
        if not node.toggle_measurement_pause():
            print("[save] Warning: could not confirm scan processing resumed. If SLAM stops updating, toggle pause once manually.")


def cmd_save(args, node):
    map_name = args.map_name or f"map_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}"
    map_path = os.path.join(MAPS_DIR, map_name)
    os.makedirs(MAPS_DIR, exist_ok=True)

    print(f"[save] Saving map → {map_path}")

    # 1. Occupancy grid
    print(f"[save] (1/2) Reading /map topic (timeout {MAP_TOPIC_TIMEOUT}s) ...")
    grid = node.get_map()
    if grid is None:
        print(f"[save] \u2717 No map received on /map within {MAP_TOPIC_TIMEOUT}s \u2014 is SLAM running?")
        sys.exit(1)
    write_pgm_yaml(grid, map_path)
    print(f"[save] \u2713 Grid map saved: {map_path}.pgm / .yaml  "
          f"({grid.info.width}\u00d7{grid.info.height} @ {grid.info.resolution}m/cell)")

    # 2. Pose graph (.posegraph + .data)
    print("[save] (2/2) Serializing pose graph ...")
    response = serialize_with_pause_retry(node, map_path)

    if response is None:
        sys.exit(1)
    if response.result != SerializePoseGraph.Response.RESULT_SUCCESS:
        print(f"[save] ✗ slam_toolbox failed to serialize pose graph (result={response.result}).")
        sys.exit(1)
    if not posegraph_artifacts_exist(map_path):
        print("[save] ✗ serialize_pose_graph returned success, but .posegraph/.data were not created.")
        sys.exit(1)
    print(f"[save] ✓ Pose graph saved: {map_path}.posegraph / .data")

    print("\n[save] Done. Files:")
    for f in sorted(os.listdir(MAPS_DIR)):
        if f.startswith(map_name):
            size = os.path.getsize(os.path.join(MAPS_DIR, f))
            print(f"  {f}  ({size // 1024} KB)")


def cmd_update(args, node):
    map_path = os.path.join(MAPS_DIR, args.map_name)
    if not posegraph_artifacts_exist(map_path):
        print(f"[update] ✗ Pose graph files not found: {map_path}.posegraph / .data")
        print("Available maps:", existing_maps() or "(none)")
        sys.exit(1)

    x, y, theta = args.x, args.y, args.theta
    match_type = (
        DeserializePoseGraph.Request.START_AT_FIRST_NODE
        if (x == 0.0 and y == 0.0 and theta == 0.0)
        else DeserializePoseGraph.Request.START_AT_GIVEN_POSE
    )
    print(f"[update] Resuming mapping from: {map_path}")
    print(f"[update] Starting pose: x={x} y={y} theta={theta}  (match_type={match_type})")

    response = node.deserialize_pose_graph(
        map_path,
        match_type,
        x,
        y,
        theta,
    )
    if response is None:
        sys.exit(1)
    print("[update] ✓ Map loaded — robot will continue building the existing map")


def cmd_load(args, node):
    map_path = os.path.join(MAPS_DIR, args.map_name)
    if not posegraph_artifacts_exist(map_path):
        print(f"[load] ✗ Pose graph files not found: {map_path}.posegraph / .data")
        print("Available maps:", existing_maps() or "(none)")
        sys.exit(1)

    x, y, theta = args.x, args.y, args.theta
    print(f"[load] Loading map for localization: {map_path}")
    print(f"[load] Starting pose: x={x} y={y} theta={theta}")

    response = node.deserialize_pose_graph(
        map_path,
        DeserializePoseGraph.Request.LOCALIZE_AT_POSE,
        x,
        y,
        theta,
    )
    if response is None:
        sys.exit(1)
    print("[load] ✓ Map loaded — robot will localize only, no new mapping")


def main():
    parser = argparse.ArgumentParser(
        description="NR AMR map management",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python3 scripts/map_action.py list
  python3 scripts/map_action.py save warehouse_v1
  python3 scripts/map_action.py update warehouse_v1
  python3 scripts/map_action.py update warehouse_v1 2.5 1.0 1.57
  python3 scripts/map_action.py load warehouse_v1
  python3 scripts/map_action.py load warehouse_v1 2.5 1.0 0.0
        """,
    )
    sub = parser.add_subparsers(dest="action", required=True)

    sub.add_parser("list", help="List saved maps")

    p_save = sub.add_parser("save", help="Save current map (SLAM must be running)")
    p_save.add_argument("map_name", nargs="?", default=None, help="Map name (default: timestamped)")

    for name, help_str in [
        ("update", "Resume mapping from a saved map"),
        ("load",   "Load a saved map for pure localization"),
    ]:
        p = sub.add_parser(name, help=help_str)
        p.add_argument("map_name", help="Map name (stem under maps/)")
        p.add_argument("x",     nargs="?", type=float, default=0.0)
        p.add_argument("y",     nargs="?", type=float, default=0.0)
        p.add_argument("theta", nargs="?", type=float, default=0.0)

    args = parser.parse_args()

    if args.action == "list":
        cmd_list(args, None)
        return

    rclpy.init()
    node = MapActionNode()
    try:
        {"save": cmd_save, "update": cmd_update, "load": cmd_load}[args.action](args, node)
    except KeyboardInterrupt:
        print("\n[map_action] Interrupted by user.")
        sys.exit(1)
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()


# 列出已有地图
# python3 scripts/map_action.py list

# # 保存当前地图
# python3 scripts/map_action.py save warehouse_v1

# # 继续在旧地图建图
# python3 scripts/map_action.py update warehouse_v1


