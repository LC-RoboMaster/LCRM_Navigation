#!/usr/bin/python3
"""Build a smooth slalom path from ordered pillars and send it via FollowPath.

The intended workflow is:
  1. Start the navigation stack (video parameters are recommended).
  2. Run this script with --listen --num-pillars N.
  3. In RViz use the "Publish Point" tool and click the pillars in the exact
     order the robot should pass them.
  4. The script computes a smooth path that loops around each clicked pillar
     on the chosen side, then optionally sends one FollowPath goal.

Start pose defaults to the current map -> gimbal_yaw_fake (or base_footprint)
transform.  Goal can be given with --goal or clicked with --goal-click.

Examples:
    # Preview only, current robot pose as start, 4 pillars clicked in RViz:
    /usr/bin/python3 tools/slalom_path.py --listen --num-pillars 4 \
        --goal 7.0,5.2 --map scans.yaml --dry-run

    # Click start, 4 pillars, then goal; preview only:
    /usr/bin/python3 tools/slalom_path.py --listen --num-pillars 4 \
        --start-click --goal-click --map scans.yaml --dry-run

    # Send after confirmation:
    /usr/bin/python3 tools/slalom_path.py --listen --num-pillars 4 \
        --goal 7.0,5.2 --confirm --map scans.yaml

    # No RViz clicking: pass coordinates directly.
    /usr/bin/python3 tools/slalom_path.py --start 0,0 --goal 7,5.2 \
        --pillars "6,1; 0,2; 6,3; 0,4" --map scans.yaml --dry-run
"""

import argparse
import math
import re
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import send_smooth_path as sp  # noqa: E402


def unit(vector):
    norm = float(np.linalg.norm(vector))
    if norm < 1e-12:
        raise ValueError("Zero-length direction between consecutive points")
    return vector / norm


def right_normal(direction):
    return np.array([direction[1], -direction[0]], dtype=float)


def left_normal(direction):
    return np.array([-direction[1], direction[0]], dtype=float)


def parse_xy(text):
    parts = re.split(r"[,\s]+", text.strip())
    if len(parts) != 2:
        raise ValueError("Expected 'x,y', got %r" % text)
    return np.array([float(parts[0]), float(parts[1])], dtype=float)


def parse_point_list(text):
    points = []
    for chunk in re.split(r"[;\n]+", text.strip()):
        chunk = chunk.strip()
        if chunk:
            points.append(parse_xy(chunk))
    return points


def parse_sides(text):
    chars = [c.upper() for c in re.sub(r"[\s,]+", "", text)]
    if any(c not in "RL" for c in chars):
        raise ValueError("--sides must only contain R and L, e.g. RLRL")
    return chars


def load_pillar_file(filename):
    import yaml

    data = yaml.safe_load(Path(filename).read_text(encoding="utf-8"))
    if isinstance(data, list):
        return {"pillars": data}
    if not isinstance(data, dict):
        raise ValueError("Pillar file must be a mapping or a list of points")
    return data


def as_array(point):
    if isinstance(point, dict):
        return np.array([float(point["x"]), float(point["y"])], dtype=float)
    return np.array([float(point[0]), float(point[1])], dtype=float)


def determine_sides(start, goal, pillars, args):
    if args.sides:
        sides = parse_sides(args.sides)
        if len(sides) != len(pillars):
            raise ValueError("--sides must have one R/L per pillar")
        return sides
    if args.side_mode == "alternate":
        first = "R" if args.first_side.lower().startswith("r") else "L"
        return [("R" if (i % 2 == 0) == (first == "R") else "L") for i in range(len(pillars))]

    # auto: pass each pillar on the side of the start->goal chord where it lies.
    chord = unit(goal - start)
    right = right_normal(chord)
    sides = []
    next_fallback = "R" if args.first_side.lower().startswith("r") else "L"
    for pillar in pillars:
        offset = float(np.dot(pillar - start, right))
        if offset > 0.05:
            side = "R"
        elif offset < -0.05:
            side = "L"
        else:
            side = next_fallback
        sides.append(side)
        next_fallback = "L" if side == "R" else "R"
    return sides


def build_loops(start, pillars, goal, sides, pass_radius, arc_step_deg):
    loops = []
    prev = start
    for index, pillar in enumerate(pillars):
        nxt = pillars[index + 1] if index + 1 < len(pillars) else goal
        a_in = unit(pillar - prev)
        a_out = unit(nxt - pillar)
        side = sides[index]
        if side == "R":
            n_in = right_normal(a_in)
            n_out = right_normal(a_out)
            a0 = math.atan2(n_in[1], n_in[0])
            a1 = math.atan2(n_out[1], n_out[0])
            sweep = (a1 - a0) % (2.0 * math.pi)
            sign = 1.0
        else:
            n_in = left_normal(a_in)
            n_out = left_normal(a_out)
            a0 = math.atan2(n_in[1], n_in[0])
            a1 = math.atan2(n_out[1], n_out[0])
            sweep = (a0 - a1) % (2.0 * math.pi)
            sign = -1.0
        if sweep > 2.0 * math.pi - 1e-3 and abs(a1 - a0) < 1e-2:
            sweep = 0.0
        count = max(2, int(math.ceil(sweep / math.radians(arc_step_deg))) + 1)
        arc = []
        for k in range(count):
            angle = a0 + sign * sweep * k / (count - 1)
            point = pillar + pass_radius * np.array([math.cos(angle), math.sin(angle)])
            arc.append(point)
        loops.append(np.asarray(arc, dtype=float))
        prev = pillar
    return loops


def add_connector(points, a, b, step, include_end):
    length = float(np.linalg.norm(b - a))
    if length < 1e-9:
        if include_end:
            points.append(b)
        return
    count = max(1, int(math.ceil(length / step)))
    start_k = 1 if include_end else 1
    end_k = count if include_end else count - 1
    for k in range(start_k, end_k + 1):
        points.append(a + (b - a) * (k / count))


def assemble_control_points(start, goal, loops, connector_step):
    points = [start]
    current = start
    for arc in loops:
        add_connector(points, current, arc[0], connector_step, include_end=False)
        points.extend(arc)
        current = arc[-1]
    add_connector(points, current, goal, connector_step, include_end=True)
    result = []
    for point in points:
        if not result or float(np.linalg.norm(point - result[-1])) > 1e-9:
            result.append(point)
    return np.asarray(result, dtype=float)


def build_path(start, goal, pillars, sides, args):
    required = args.robot_radius + args.pillar_radius + args.clearance
    if args.pass_radius < required:
        raise ValueError(
            "pass radius %.3fm is smaller than robot_radius + pillar_radius + "
            "clearance = %.3fm" % (args.pass_radius, required)
        )
    loops = build_loops(start, pillars, goal, sides, args.pass_radius, args.arc_step)
    control = assemble_control_points(start, goal, loops, args.connector_step)
    dense = sp.centripetal_catmull_rom(control, args.spline_samples, 0.5)
    sampled = sp.arc_length_resample(dense, args.spacing)
    return sampled, loops, required


def make_path_message(points, frame):
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path

    yaws = sp.yaw_from_points(points)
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
    return path


def action_name(args):
    if args.action:
        return args.action
    namespace = args.namespace.strip("/")
    return "/%s/follow_path" % namespace if namespace else "/follow_path"


def send_path_action(node, path, args):
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import FollowPath
    from rclpy.action import ActionClient

    name = action_name(args)
    client = ActionClient(node, FollowPath, name)
    node.get_logger().info("Waiting for FollowPath action %s ..." % name)
    if not client.wait_for_server(timeout_sec=args.wait):
        node.get_logger().error("FollowPath action %s not available" % name)
        return 1

    goal = FollowPath.Goal()
    goal.path = path
    goal.controller_id = args.controller_id
    goal.goal_checker_id = args.goal_checker
    last_feedback = [0.0]

    def feedback_callback(feedback_msg):
        now = time.monotonic()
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
    rclpy_spin_until(node, send_future)
    goal_handle = send_future.result()
    if goal_handle is None or not goal_handle.accepted:
        node.get_logger().error("FollowPath goal was rejected")
        return 1

    result_future = goal_handle.get_result_async()
    try:
        rclpy_spin_until(node, result_future)
    except KeyboardInterrupt:
        node.get_logger().info("Cancel requested, cancelling FollowPath goal ...")
        cancel_future = goal_handle.cancel_goal_async()
        rclpy_spin_until(node, cancel_future)
        return 130

    result = result_future.result()
    status = result.status if result is not None else GoalStatus.STATUS_UNKNOWN
    node.get_logger().info("FollowPath finished with status %s" % status)
    return 0 if status == GoalStatus.STATUS_SUCCEEDED else 1


def rclpy_spin_until(node, future):
    import rclpy

    rclpy.spin_until_future_complete(node, future)


def lookup_tf_xy(node, buffer, frames, timeout):
    import rclpy
    from builtin_interfaces.msg import Time
    from tf2_ros import TransformException

    deadline = time.time() + timeout
    last_error = None
    while rclpy.ok() and time.time() < deadline:
        for frame in frames:
            try:
                transform = buffer.lookup_transform("map", frame, Time())
                translation = transform.transform.translation
                return np.array([translation.x, translation.y], dtype=float)
            except TransformException as exc:
                last_error = exc
        rclpy.spin_once(node, timeout_sec=0.1)
    if last_error is not None:
        node.get_logger().error("Could not look up robot pose: %s" % last_error)
    return None


def transform_clicked_point(msg, buffer):
    frame = msg.header.frame_id or "map"
    if frame == "map":
        return np.array([msg.point.x, msg.point.y], dtype=float)
    from builtin_interfaces.msg import Time
    from tf2_geometry_msgs import do_transform_point

    transform = buffer.lookup_transform("map", frame, Time())
    point = do_transform_point(msg, transform)
    return np.array([point.point.x, point.point.y], dtype=float)


def report_and_check(path, pillars, start, goal, sides, args):
    length = float(np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1])).sum())
    args.path_length = length
    curvature = sp.path_curvature(path, args.spacing)
    max_curvature = float(curvature.max()) if len(curvature) else 0.0
    print("path_points=%d length=%.3fm" % (len(path), length))
    print("sides=%s max_curvature=%.3f 1/m points_above_0.4=%d points_above_0.7=%d" % (
        "".join(sides), max_curvature,
        int((curvature > 0.4).sum()), int((curvature > 0.7).sum())))
    if max_curvature > 0.7:
        print("WARNING: max curvature > 0.7 1/m; the current video controller "
              "will still slow down by up to 50% in those turns")
    required = args.robot_radius + args.pillar_radius + args.clearance
    pillar_ok = True
    for index, pillar in enumerate(pillars):
        distance = float(np.linalg.norm(path - pillar, axis=1).min())
        status = "OK" if distance >= required else "FAIL"
        print("pillar_%d=(%.3f, %.3f) min_center_distance=%.3fm %s" % (
            index + 1, pillar[0], pillar[1], distance, status))
        if distance < required:
            pillar_ok = False
    print("pillar_clearance_required=%.3fm" % required)

    map_ok = True
    if args.map_yaml:
        ok, min_clearance, where, sample, reason = sp.check_clearance(
            path, args.map_yaml, args.robot_radius, args.clearance, args.block_unknown
        )
        print("map_check=%s min_clearance=%.3fm at (%.3f, %.3f) sample=%d %s" % (
            "OK" if ok else "FAIL", min_clearance, where[0], where[1], sample, reason))
        map_ok = ok
    else:
        print("map_check=skipped (pass --map to validate against a static map)")
    return pillar_ok and map_ok


def finish_path(path, start, goal, pillars, sides, args, node):
    ok = report_and_check(path, pillars, start, goal, sides, args)
    if not ok and not args.force:
        print("Clearance check failed; nothing sent. Use --force to override.")
        return 2
    if args.save:
        sp.save_path_yaml(path, "map", args.save)
        print("saved path to %s" % args.save)
    if args.dry_run:
        print("dry-run: path not sent")
        return 0
    if args.confirm:
        try:
            answer = input("Press Enter to send FollowPath, type n to cancel: ")
        except EOFError:
            print("No confirmation input; cancelled")
            return 1
        if answer.strip().lower().startswith("n"):
            return 1
    path_msg = make_path_message(path, "map")
    return send_path_action(node, path_msg, args)


def run_listen(args, node, tf_buffer, initial_data):
    import rclpy
    from geometry_msgs.msg import PointStamped

    if args.goal is not None and args.goal_click:
        raise ValueError("Choose either --goal or --goal-click, not both")
    if args.start is not None and args.start_click:
        raise ValueError("Choose either --start or --start-click, not both")
    if args.num_pillars is None:
        raise ValueError("--listen requires --num-pillars N")
    if args.goal is None and not args.goal_click:
        raise ValueError("--listen requires --goal or --goal-click")

    start = parse_xy(args.start) if args.start is not None else None
    goal = parse_xy(args.goal) if args.goal is not None else None
    if start is None and not args.start_click:
        frames = [args.start_frame] if args.start_frame else [
            "gimbal_yaw_fake", "base_footprint", "base_link"
        ]
        start = lookup_tf_xy(node, tf_buffer, frames, args.tf_timeout)
        if start is None:
            raise RuntimeError(
                "Could not get start pose from TF; pass --start x,y or use --start-click"
            )
        node.get_logger().info("start from TF: (%.3f, %.3f)" % (start[0], start[1]))

    state = {
        "start_click": None,
        "goal_click": None,
        "pillars": [],
        "done": False,
    }
    total_clicks = (1 if args.start_click else 0) + args.num_pillars + (
        1 if args.goal_click else 0
    )

    def on_click(msg):
        if state["done"]:
            node.get_logger().warn("Extra click ignored: sequence already complete")
            return
        try:
            point = transform_clicked_point(msg, tf_buffer)
        except Exception as exc:  # noqa: BLE001
            node.get_logger().error("Could not transform clicked point to map: %s" % exc)
            return
        click_index = len(state["pillars"]) + (1 if state["start_click"] is not None else 0) \
            + (1 if state["goal_click"] is not None else 0) + 1
        if args.start_click and state["start_click"] is None:
            state["start_click"] = point
            print("click %d/%d: start = (%.3f, %.3f)" % (
                click_index, total_clicks, point[0], point[1]), flush=True)
        elif len(state["pillars"]) < args.num_pillars:
            state["pillars"].append(point)
            print("click %d/%d: pillar %d = (%.3f, %.3f)" % (
                click_index, total_clicks, len(state["pillars"]), point[0], point[1]),
                flush=True)
        elif args.goal_click and state["goal_click"] is None:
            state["goal_click"] = point
            print("click %d/%d: goal = (%.3f, %.3f)" % (
                click_index, total_clicks, point[0], point[1]), flush=True)
        else:
            node.get_logger().warn("Extra click ignored")
            return
        if (
            (not args.start_click or state["start_click"] is not None)
            and len(state["pillars"]) == args.num_pillars
            and (not args.goal_click or state["goal_click"] is not None)
        ):
            state["done"] = True

    subscription = node.create_subscription(PointStamped, args.clicked_topic, on_click, 10)
    sequence = (["start"] if args.start_click else []) + [
        "pillar %d" % (i + 1) for i in range(args.num_pillars)
    ] + (["goal"] if args.goal_click else [])
    node.get_logger().info(
        "Publish points in this order via RViz Publish Point: %s" % ", ".join(sequence)
    )
    try:
        while rclpy.ok() and not state["done"]:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info("Cancelled before all clicks were collected")
        return 130
    finally:
        node.destroy_subscription(subscription)

    start = state["start_click"] if args.start_click else start
    goal = state["goal_click"] if args.goal_click else goal
    pillars = state["pillars"]
    if start is None or goal is None:
        raise RuntimeError("Missing start or goal point")
    sides = determine_sides(start, goal, pillars, args)
    path, loops, required = build_path(start, goal, pillars, sides, args)
    print("start=(%.3f, %.3f) goal=(%.3f, %.3f)" % (start[0], start[1], goal[0], goal[1]))
    return finish_path(path, start, goal, pillars, sides, args, node)


def run_offline(args, node, tf_buffer, data):
    if args.start_click or args.goal_click:
        raise ValueError("--start-click/--goal-click are only valid with --listen")
    pillars_data = data.get("pillars") if data else None
    if args.pillars:
        pillars = parse_point_list(args.pillars)
    elif pillars_data:
        pillars = [as_array(p) for p in pillars_data]
    else:
        raise ValueError("Provide --pillars, --pillars-file, or --listen")
    if not pillars:
        raise ValueError("No pillars provided")

    start_text = args.start
    if start_text is None and data and data.get("start") is not None:
        start_text = data["start"]
    goal_text = args.goal
    if goal_text is None and data and data.get("goal") is not None:
        goal_text = data["goal"]
    if goal_text is None:
        raise ValueError("Provide --goal (or a goal in --pillars-file)")

    goal = parse_xy(goal_text) if isinstance(goal_text, str) else as_array(goal_text)
    if start_text is None:
        frames = [args.start_frame] if args.start_frame else [
            "gimbal_yaw_fake", "base_footprint", "base_link"
        ]
        start = lookup_tf_xy(node, tf_buffer, frames, args.tf_timeout)
        if start is None:
            raise RuntimeError(
                "Could not get start pose from TF; pass --start x,y"
            )
        node.get_logger().info("start from TF: (%.3f, %.3f)" % (start[0], start[1]))
    else:
        start = parse_xy(start_text) if isinstance(start_text, str) else as_array(start_text)

    sides = determine_sides(start, goal, pillars, args)
    path, loops, required = build_path(start, goal, pillars, sides, args)
    print("start=(%.3f, %.3f) goal=(%.3f, %.3f)" % (start[0], start[1], goal[0], goal[1]))
    return finish_path(path, start, goal, pillars, sides, args, node)


def main():
    parser = argparse.ArgumentParser(description="Compute a pillar slalom path and send it with FollowPath")
    parser.add_argument("--listen", action="store_true", help="Collect pillars from RViz Publish Point clicks")
    parser.add_argument("--num-pillars", type=int, default=None, help="Number of pillar clicks to collect")
    parser.add_argument("--clicked-topic", default="/clicked_point", help="PointStamped topic published by RViz")
    parser.add_argument("--start-click", action="store_true", help="First click is the start pose")
    parser.add_argument("--goal-click", action="store_true", help="Last click is the goal pose")
    parser.add_argument("--start", default=None, help="Start pose 'x,y' (default: current TF pose)")
    parser.add_argument("--goal", default=None, help="Goal pose 'x,y'")
    parser.add_argument("--start-frame", default="", help="TF frame to use for current robot pose")
    parser.add_argument("--tf-timeout", type=float, default=3.0)
    parser.add_argument("--pillars", help="Ordered pillars: 'x,y; x,y; ...'")
    parser.add_argument("--pillars-file", help="YAML with pillars (and optional start/goal)")
    parser.add_argument("--side-mode", choices=["auto", "alternate"], default="auto",
                        help="auto: outside relative to start->goal chord; alternate: alternate sides")
    parser.add_argument("--first-side", choices=["left", "right"], default="right")
    parser.add_argument("--sides", default="", help="Explicit R/L per pillar, e.g. RLRL")
    parser.add_argument("--pass-radius", type=float, default=1.0,
                        help="Path centerline distance from each pillar center")
    parser.add_argument("--pillar-radius", type=float, default=0.15,
                        help="Pillar circumscribed radius (0.15 for a 0.2m cube)")
    parser.add_argument("--robot-radius", type=float, default=0.35)
    parser.add_argument("--clearance", type=float, default=0.05)
    parser.add_argument("--arc-step", type=float, default=15.0, help="Degrees between arc points")
    parser.add_argument("--connector-step", type=float, default=0.25)
    parser.add_argument("--spacing", type=float, default=0.05, help="Output path sample spacing")
    parser.add_argument("--spline-samples", type=int, default=32)
    parser.add_argument("--map", dest="map_yaml", default="", help="Map YAML for optional wall clearance check")
    parser.add_argument("--block-unknown", action="store_true")
    parser.add_argument("--save", default="", help="Save the generated path YAML")
    parser.add_argument("--dry-run", action="store_true", help="Compute/check only; do not send")
    parser.add_argument("--confirm", action="store_true", help="Prompt before sending")
    parser.add_argument("--force", action="store_true", help="Send even if clearance checks fail")
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--action", default="")
    parser.add_argument("--controller-id", default="FollowPath")
    parser.add_argument("--goal-checker", default="")
    parser.add_argument("--wait", type=float, default=10.0)
    args = parser.parse_args()

    data = load_pillar_file(args.pillars_file) if args.pillars_file else None

    need_node = args.listen or (not args.dry_run) or (
        args.start is None and not args.start_click and not (data and data.get("start") is not None)
    )
    node = None
    tf_buffer = None
    listener = None
    rclpy = None
    if need_node:
        import rclpy as _rclpy
        from rclpy.node import Node
        from tf2_ros import Buffer, TransformListener

        rclpy = _rclpy
        rclpy.init()
        node = Node("slalom_path")
        tf_buffer = Buffer()
        listener = TransformListener(tf_buffer, node)

    try:
        if args.listen:
            return run_listen(args, node, tf_buffer, data)
        return run_offline(args, node, tf_buffer, data)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy is not None and rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, RuntimeError) as exc:
        print("ERROR: %s" % exc, file=sys.stderr)
        sys.exit(2)
