"""Replay the same controller with ideal, synthetic sensor readings."""

import argparse
import json
from math import atan2, cos, degrees, hypot, inf, isfinite, radians, sin

from controllers.cove_follow.fusion import (
    CAMERA_FOV, DT, END_TIME, OBSTACLE, SENSOR_X, START_FOLLOWER, TOF_LIMIT,
    Follower, Pose, column_bearing, leader_pose, marker_hidden,
)


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def box_depth(origin, angle, box, length, width):
    dx, dy = origin[0] - box.x, origin[1] - box.y
    c, s = cos(box.yaw), sin(box.yaw)
    local_point = (c * dx + s * dy, -s * dx + c * dy)
    local_ray = (cos(angle - box.yaw), sin(angle - box.yaw))
    entry, exit_at = 0.0, inf
    for origin_axis, ray_axis, half_size in zip(local_point, local_ray, (length / 2, width / 2)):
        if abs(ray_axis) < 1e-9:
            if abs(origin_axis) > half_size:
                return inf
            continue
        crossings = sorted(((-half_size - origin_axis) / ray_axis, (half_size - origin_axis) / ray_axis))
        entry = max(entry, crossings[0])
        exit_at = min(exit_at, crossings[1])
    return entry if entry <= exit_at else inf


def simulated_sensors(follower, leader, time):
    origin = follower.front(SENSOR_X)
    tag = leader.front(-0.065)
    tag_dx, tag_dy = tag[0] - origin[0], tag[1] - origin[1]
    camera_angle = wrap(atan2(tag_dy, tag_dx) - follower.yaw)
    rear_facing = tag_dx * cos(leader.yaw) + tag_dy * sin(leader.yaw) > 0
    if (marker_hidden(time) or abs(camera_angle) > CAMERA_FOV / 2 or not rear_facing
            or hypot(tag_dx, tag_dy) > 1.0):
        camera_angle = None

    x, y, length, width = OBSTACLE
    obstacle = Pose(x, y, 0)
    grid = [inf] * 64
    sources = {}
    for col in range(8):
        local_angle = column_bearing(col)
        ray = follower.yaw + local_angle
        to_leader = box_depth(origin, ray, leader, 0.124, 0.100)
        to_obstacle = box_depth(origin, ray, obstacle, length, width)
        distance = min(to_leader, to_obstacle) * cos(local_angle)
        if 0.035 <= distance <= TOF_LIMIT:
            grid[24 + col] = grid[32 + col] = distance
            sources[col] = "leader" if to_leader < to_obstacle else "obstacle"
    return camera_angle, grid, sources


def compact_pose(pose):
    return [round(pose.x * 100, 1), round(pose.y * 100, 1), round(degrees(pose.yaw), 1)]


def centimetres(distance):
    return None if distance is None or not isfinite(distance) else round(100 * distance, 1)


def replay():
    control = Follower()
    follower = START_FOLLOWER
    frames = []
    for tick in range(round(END_TIME / DT) + 1):
        time = tick * DT
        leader = leader_pose(time)
        camera, grid, sources = simulated_sensors(follower, leader, time)
        hint = control.search_hint(time)
        command = control.update(time, camera, grid)
        target = command.target
        chosen = () if target is None else target.columns
        frames.append({
            "t": round(time, 3), "l": compact_pose(leader), "f": compact_pose(follower),
            "c": None if camera is None else round(degrees(camera), 1),
            "h": None if hint is None else round(degrees(hint), 1),
            "d": [centimetres(depth) for depth in grid[24:32]],
            "u": chosen, "m": command.mode,
            "v": centimetres(command.speed),
            "g": None if target is None else centimetres(target.gap),
            "n": centimetres(command.nearest),
            "b": None if target is None else round(degrees(target.bearing), 1),
            "o": any(sources.get(col) == "obstacle" for col in chosen),
        })
        follower = follower.advance(command.speed, command.yaw_rate)
    return frames


def verify(frames):
    assert len(frames) == 161
    assert any(frame["c"] is not None and frame["c"] > 4 and frame["m"] == "camera" for frame in frames)
    assert all(frame["m"] == "tof" for frame in frames if 3.20 <= frame["t"] < 3.59)
    assert any(frame["m"] == "stopped" and frame["v"] == 0 for frame in frames if 6.95 <= frame["t"] < 7.17)
    assert any(frame["m"] == "camera" for frame in frames if 7.17 <= frame["t"] < 7.40)
    assert any(frame["g"] is not None and frame["n"] is not None and frame["g"] - frame["n"] > 6
               for frame in frames)
    assert not any(frame["o"] for frame in frames), "Controller selected the side obstacle."
    assert all(0 <= frame["v"] <= 28 for frame in frames)
    assert all(frame["v"] <= 8.5 for frame in frames if frame["m"] == "tof")
    assert frames[-1]["v"] < 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="Print frame data for visualization.")
    args = parser.parse_args()
    data = replay()
    verify(data)
    if args.json:
        print(json.dumps(data, separators=(",", ":")))
    else:
        print("Passed: turn, nearby-object rejection, short ToF fallback, timeout, reacquisition, and stop–go.")
        for mode in ("camera", "tof", "stopped"):
            count = sum(frame["m"] == mode for frame in data)
            print(f"{mode:7}: {count:3} frames")
