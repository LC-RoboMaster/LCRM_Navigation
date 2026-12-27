#!/usr/bin/python3
"""Fit a smooth path through waypoints and send it to Nav2's FollowPath action.

This bypasses the planner and BehaviorTree completely: the controller receives
one complete path and follows it until its end.  Intermediate waypoints are
only spline control points, so the robot does not stop there.

Examples:
    # Dry run: only generate and check the path, no ROS node is created.
    /usr/bin/python3 tools/send_smooth_path.py \
        --points "0,0; 7.0,0.45; 7.55,1.0; 7.0,1.55" \
        --map src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/scans.yaml \
        --dry-run

    # Send to the default namespace red_standard_robot1.
    /usr/bin/python3 tools/send_smooth_path.py \
        --points-file tools/s_waypoints.yaml \
        --map src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/scans.yaml

The map check is optional but recommended: it rejects a smoothed path whose
center comes closer than robot_radius + clearance to a map obstacle/unknown
cell, before anything is sent to the robot.  The map walls are not Gazebo
physics, so this only validates against the static map (the local costmap is
not consulted).
"""

import argparse
import math
import re
import sys
from pathlib import Path

import numpy as np


def parse_cli_points(text):
    points = []
    for chunk in re.split(r"[;\n]+", text.strip()):
        chunk = chunk.strip()
        if not chunk:
            continue
        parts = re.split(r"[,\s]+", chunk)
        if len(parts) != 2:
            raise ValueError("Each point must be 'x,y': %r" % chunk)
        points.append((float(parts[0]), float(parts[1])))
    return points


def load_points_file(filename):
    import yaml

    data = yaml.safe_load(Path(filename).read_text(encoding="utf-8"))
    frame = "map"
    if isinstance(data, dict):
        frame = str(data.get("frame_id", data.get("frame", "map")))
        data = data.get("points", data.get("waypoints"))
    if not isinstance(data, list):
        raise ValueError("Waypoint file must contain a list of points")
    points = []
    for item in data:
        if isinstance(item, dict):
            points.append((float(item["x"]), float(item["y"])))
        elif isinstance(item, (list, tuple)) and len(item) >= 2:
            points.append((float(item[0]), float(item[1])))
        else:
            raise ValueError("Cannot parse waypoint: %r" % (item,))
    return points, frame


def deduplicate(points):
    result = []
    for point in points:
        if not result or math.hypot(point[0] - result[-1][0], point[1] - result[-1][1]) > 1e-9:
            result.append(point)
    return result


def centripetal_catmull_rom(points, samples_per_segment=64, alpha=0.5):
    """Interpolating spline through all points (Barry-Goldman formulation)."""
    pts = np.asarray(points, dtype=float)
    if len(pts) == 2:
        t = np.linspace(0.0, 1.0, samples_per_segment + 1)[:, None]
        return pts[0] + t * (pts[1] - pts[0])

    ext = np.vstack((2.0 * pts[0] - pts[1], pts, 2.0 * pts[-1] - pts[-2]))
    out = [pts[0]]
    for i in range(1, len(ext) - 2):
        p0, p1, p2, p3 = ext[i - 1], ext[i], ext[i + 1], ext[i + 2]

        def knot(ti, pa, pb):
            return ti + max(float(np.linalg.norm(pb - pa)), 1e-9) ** alpha

        t0 = 0.0
        t1 = knot(t0, p0, p1)
        t2 = knot(t1, p1, p2)
        t3 = knot(t2, p2, p3)
        ts = np.linspace(t1, t2, samples_per_segment + 1)
        t = ts[:, None]
        a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1
        a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
        a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
        b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2
        b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3
        c = (t2 - t) / (t2 - t0) * b1 + (t - t0) / (t2 - t0) * b2
        out.extend(c[1:])
    return np.asarray(out)


def polyline_dense(points, samples_per_segment=64):
    pts = np.asarray(points, dtype=float)
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        t = np.linspace(0.0, 1.0, samples_per_segment + 1)[1:, None]
        out.extend(a + t * (b - a))
    return np.asarray(out)


def arc_length_resample(polyline, spacing):
    pts = np.asarray(polyline, dtype=float)
    seg = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
    total = float(seg.sum())
    if total < 1e-9:
        return pts[:1]
    s = np.concatenate(([0.0], np.cumsum(seg)))
    targets = np.arange(0.0, total + 1e-9, spacing)
    if total - targets[-1] > 1e-9:
        targets = np.append(targets, total)
    x = np.interp(targets, s, pts[:, 0])
    y = np.interp(targets, s, pts[:, 1])
    return np.column_stack((x, y))


def path_curvature(points, spacing):
    if len(points) < 3:
        return np.zeros(len(points))
    dx = np.gradient(points[:, 0], spacing)
    dy = np.gradient(points[:, 1], spacing)
    ddx = np.gradient(dx, spacing)
    ddy = np.gradient(dy, spacing)
    denom = np.power(dx * dx + dy * dy, 1.5)
    curvature = np.zeros(len(points))
    valid = denom > 1e-12
    curvature[valid] = np.abs(dx[valid] * ddy[valid] - dy[valid] * ddx[valid]) / denom[valid]
    return curvature


def load_map(yaml_path, block_unknown=False):
    import yaml
    from PIL import Image
    from scipy.ndimage import distance_transform_edt

    yaml_path = Path(yaml_path).resolve()
    info = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    image = Image.open(yaml_path.parent / info["image"]).convert("L")
    arr = np.asarray(image)
    negate = bool(info.get("negate", 0))
    # "v" is whiteness: map_saver writes free=254, unknown=205, occupied=0.
    v = 255 - arr if negate else arr
    free = v >= 240
    occupied = v <= 50
    blocked = ~free if block_unknown else occupied
    distance = distance_transform_edt(~blocked) * float(info["resolution"])
    origin = info["origin"]
    return {
        "array": arr,
        "free": free,
        "distance": distance,
        "resolution": float(info["resolution"]),
        "origin_x": float(origin[0]),
        "origin_y": float(origin[1]),
        "height": arr.shape[0],
        "width": arr.shape[1],
    }


def check_clearance(points, map_path, robot_radius, clearance, block_unknown=False):
    map_info = load_map(map_path, block_unknown=block_unknown)
    resolution = map_info["resolution"]
    cols = np.floor((points[:, 0] - map_info["origin_x"]) / resolution).astype(int)
    rows = map_info["height"] - 1 - np.floor(
        (points[:, 1] - map_info["origin_y"]) / resolution
    ).astype(int)
    inside = (
        (cols >= 0) & (cols < map_info["width"]) & (rows >= 0) & (rows < map_info["height"])
    )
    if not np.all(inside):
        idx = int(np.argmin(inside))
        return False, 0.0, points[idx], idx, "path leaves the map"
    clearances = map_info["distance"][rows, cols]
    required = robot_radius + clearance
    min_index = int(np.argmin(clearances))
    if clearances[min_index] < required:
        return (
            False,
            float(clearances[min_index]),
            points[min_index],
            min_index,
            "clearance %.3fm < required %.3fm" % (clearances[min_index], required),
        )
    return True, float(clearances[min_index]), points[min_index], min_index, "ok"


def yaw_from_points(points):
    yaws = np.zeros(len(points))
    if len(points) < 2:
        return yaws
    dx = np.gradient(points[:, 0])
    dy = np.gradient(points[:, 1])
    yaws = np.arctan2(dy, dx)
    return yaws


def save_path_yaml(points, frame, filename):
    import yaml

    data = {
        "frame_id": frame,
        "points": [[float(p[0]), float(p[1])] for p in points],
    }
    Path(filename).write_text(
        yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8"
    )


def send_follow_path(points, frame, args):
    import rclpy
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import FollowPath
    from nav_msgs.msg import Path
    from rclpy.action import ActionClient
    from rclpy.node import Node

    yaws = yaw_from_points(points)
    path = Path()
    path.header.frame_id = frame
    path.header.stamp = Time(sec=0, nanosec=0)
    for (x, y), yaw in zip(points, yaws):
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.header.stamp = Time(sec=0, nanosec=0)
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        path.poses.append(pose)

    rclpy.init()
    node = Node("send_smooth_path")
    namespace = args.namespace.strip("/")
    if args.action:
        action_name = args.action
    elif namespace:
        action_name = "/%s/follow_path" % namespace
    else:
        action_name = "/follow_path"

    client = ActionClient(node, FollowPath, action_name)
    node.get_logger().info("Waiting for FollowPath action %s ..." % action_name)
    if not client.wait_for_server(timeout_sec=args.wait):
        node.get_logger().error(
            "FollowPath action %s not available. Is controller_server running "
            "with the right namespace?" % action_name
        )
        node.destroy_node()
        rclpy.shutdown()
        return 1

    goal = FollowPath.Goal()
    goal.path = path
    goal.controller_id = args.controller_id
    goal.goal_checker_id = args.goal_checker

    last_feedback = [0.0]

    def feedback_callback(feedback_msg):
        now = node.get_clock().now().nanoseconds / 1e9
        if now - last_feedback[0] < 0.5:
            return
        last_feedback[0] = now
        feedback = feedback_msg.feedback
        node.get_logger().info(
            "FollowPath feedback: distance_to_goal=%.2fm speed=%.2fm/s"
            % (feedback.distance_to_goal, feedback.speed)
        )

    node.get_logger().info(
        "Sending %d poses, path length %.2fm, controller=%s"
        % (len(path.poses), args.path_length, args.controller_id)
    )
    send_future = client.send_goal_async(goal, feedback_callback=feedback_callback)
    rclpy.spin_until_future_complete(node, send_future)
    goal_handle = send_future.result()
    if goal_handle is None or not goal_handle.accepted:
        node.get_logger().error("FollowPath goal was rejected")
        node.destroy_node()
        rclpy.shutdown()
        return 1

    result_future = goal_handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, result_future)
    except KeyboardInterrupt:
        node.get_logger().info("Cancel requested, cancelling FollowPath goal ...")
        goal_handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, goal_handle.cancel_goal_async())
        node.destroy_node()
        rclpy.shutdown()
        return 130

    result = result_future.result()
    status = result.status if result is not None else GoalStatus.STATUS_UNKNOWN
    node.get_logger().info("FollowPath finished with status %s" % status)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if status == GoalStatus.STATUS_SUCCEEDED else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--points", help="Waypoints: 'x,y; x,y; ...'")
    source.add_argument("--points-file", help="YAML with a points/waypoints list")
    parser.add_argument("--frame", default=None, help="Path frame_id (default: map/file frame)")
    parser.add_argument("--spacing", type=float, default=0.05, help="Path sample spacing in meters")
    parser.add_argument("--samples-per-segment", type=int, default=64)
    parser.add_argument("--alpha", type=float, default=0.5, help="Catmull-Rom tension, 0.5 = centripetal")
    parser.add_argument("--no-smooth", action="store_true", help="Use straight polyline instead of spline")
    parser.add_argument("--map", dest="map_yaml", default="", help="Map YAML for optional clearance check")
    parser.add_argument("--robot-radius", type=float, default=0.35)
    parser.add_argument("--clearance", type=float, default=0.05)
    parser.add_argument(
        "--block-unknown",
        action="store_true",
        help="Also treat unknown map cells as obstacles (default: only occupied cells)",
    )
    parser.add_argument("--save", default="", help="Write the generated path to YAML")
    parser.add_argument("--dry-run", action="store_true", help="Generate/check only, do not send an action")
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--action", default="", help="Override action name, e.g. /red_standard_robot1/follow_path")
    parser.add_argument("--controller-id", default="FollowPath")
    parser.add_argument("--goal-checker", default="")
    parser.add_argument("--wait", type=float, default=10.0, help="Seconds to wait for action server")
    args = parser.parse_args()

    if args.points_file:
        points, file_frame = load_points_file(args.points_file)
    else:
        points, file_frame = parse_cli_points(args.points), "map"
    points = deduplicate(points)
    if len(points) < 2:
        parser.error("At least two distinct waypoints are required")
    frame = args.frame or file_frame

    if args.no_smooth:
        dense = polyline_dense(points, args.samples_per_segment)
    else:
        dense = centripetal_catmull_rom(points, args.samples_per_segment, args.alpha)
    sampled = arc_length_resample(dense, args.spacing)
    if len(sampled) < 2:
        parser.error("Generated path has fewer than two samples")
    args.path_length = float(
        np.hypot(np.diff(sampled[:, 0]), np.diff(sampled[:, 1])).sum()
    )

    curvature = path_curvature(sampled, args.spacing)
    max_curvature = float(curvature.max()) if len(curvature) else 0.0
    print("frame=%s waypoints=%d path_points=%d length=%.3fm" % (
        frame, len(points), len(sampled), args.path_length))
    print("max_curvature=%.3f 1/m  points_above_0.4=%d  points_above_0.7=%d" % (
        max_curvature, int((curvature > 0.4).sum()), int((curvature > 0.7).sum())))

    if args.map_yaml:
        ok, min_clearance, where, index, reason = check_clearance(
            sampled, args.map_yaml, args.robot_radius, args.clearance, args.block_unknown
        )
        print("map_check=%s min_clearance=%.3fm at (% .3f, % .3f) sample=%d %s" % (
            "OK" if ok else "FAIL", min_clearance, where[0], where[1], index, reason))
        if not ok:
            return 2
    else:
        print("map_check=skipped (pass --map to validate against the static map)")

    if args.save:
        save_path_yaml(sampled, frame, args.save)
        print("saved path to %s" % args.save)

    if args.dry_run:
        return 0
    return send_follow_path(sampled, frame, args)


if __name__ == "__main__":
    sys.exit(main())
