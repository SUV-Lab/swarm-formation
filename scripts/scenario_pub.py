#!/usr/bin/env python3
"""Print the obstacle message command for an explicitly obstacle-only request."""
import sys

M_TO_U = 0.01  # kMetresToUnits, obstacle_scenario_panel.cpp


def obstacles_msg(root):
    specs = []
    for node in root.get("dynamic_obstacles") or []:
        t = node.get("type", "")
        if t not in ("sphere", "box"):
            continue  # panel skips unknown kinds silently
        cx, cy, cz = node["center"]
        if t == "box":
            sx, sy, sz = node["size"]
            if min(sx, sy, sz) <= 0.0:
                raise SystemExit("box entry has non-positive size")
            specs.append(
                "{kind: 1, center: {x: %g, y: %g, z: %g}, radius: 0.0, "
                "size: {x: %g, y: %g, z: %g}, model: '%s'}"
                % (cx, cy, cz * M_TO_U, sx * M_TO_U, sy * M_TO_U, sz * M_TO_U,
                   node.get("model", ""))
            )
        else:
            r = float(node.get("radius", 0.0))
            if r <= 0.0:
                raise SystemExit("sphere entry has non-positive radius")
            specs.append(
                "{kind: 0, center: {x: %g, y: %g, z: %g}, radius: %g, "
                "size: {x: 0.0, y: 0.0, z: 0.0}, model: '%s'}"
                % (cx, cy, cz * M_TO_U, r * M_TO_U, node.get("model", ""))
            )
    return len(specs), "{replace: true, obstacles: [%s]}" % ", ".join(specs)


def main():
    args = [arg for arg in sys.argv[1:] if not arg.startswith("--")]
    flags = {arg for arg in sys.argv[1:] if arg.startswith("--")}
    if flags != {"--obstacles-only"}:
        raise SystemExit("Legacy risk_zones publication has been retired. "
                         "Only explicit --obstacles-only requests are supported.")
    if len(args) != 1:
        raise SystemExit("usage: scenario_pub.py --obstacles-only <scenario.yaml>")

    import yaml
    with open(args[0]) as stream:
        root = yaml.safe_load(stream)
    if not isinstance(root, dict) or "dynamic_obstacles" not in root:
        raise SystemExit("Missing dynamic_obstacles input")
    if "risk_zones" in root:
        raise SystemExit("Legacy risk_zones input has been retired.")
    count, message = obstacles_msg(root)
    print(f"# {args[0]}: {count} obstacles", file=sys.stderr)
    print("timeout 60 ros2 topic pub -1 /mission/obstacles "
          f'mmp_mission_msgs/msg/DynamicObstacleArray "{message}" >/dev/null 2>&1')


if __name__ == "__main__":
    main()
