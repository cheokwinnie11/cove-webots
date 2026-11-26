"""Camera bearings and an 8×8 depth image in metres, independent of Webots."""

from dataclasses import dataclass
from math import atan, cos, degrees, isfinite, radians, sin, tan
from statistics import median

STEP_MS = 64
DT = STEP_MS / 1000
TARGET_GAP = 0.20
TOF_FOV = radians(60)
CAMERA_FOV = radians(90)
TOF_LIMIT = 0.72
SENSOR_X = 0.067
OBSTACLE = (0.44, -0.13, 0.075, 0.06)
END_TIME = 10.24


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def front(self, offset):
        return self.x + offset * cos(self.yaw), self.y + offset * sin(self.yaw)

    def advance(self, speed, yaw_rate):
        half_turn = yaw_rate * DT / 2
        x = self.x + speed * DT * cos(self.yaw + half_turn)
        y = self.y + speed * DT * sin(self.yaw + half_turn)
        return Pose(x, y, self.yaw + 2 * half_turn)


START_FOLLOWER = Pose(-0.332, 0, 0)


def leader_pose(time):
    speed = 0.17
    straight_length = 0.38
    radius = 0.48
    turn = radians(65)
    distance = speed * min(time, 8.0)
    if distance <= straight_length:
        return Pose(distance, 0, 0)
    arc_yaw = min((distance - straight_length) / radius, turn)
    remaining = max(0, distance - straight_length - radius * turn)
    return Pose(
        straight_length + radius * sin(arc_yaw) + remaining * cos(turn),
        radius * (1 - cos(arc_yaw)) + remaining * sin(turn),
        arc_yaw,
    )


def marker_hidden(time):
    return 3.20 <= time < 3.59 or 6.40 <= time < 7.17


def column_bearing(column):
    return atan((1 - 2 * (column + 0.5) / 8) * tan(TOF_FOV / 2))


@dataclass(frozen=True)
class Target:
    bearing: float
    gap: float
    columns: tuple[int, ...]


@dataclass(frozen=True)
class Command:
    mode: str
    speed: float
    yaw_rate: float
    target: Target | None
    nearest: float | None


class Follower:
    """Use vision to acquire a leader and bounded ToF tracking to bridge dropouts."""

    def __init__(self):
        self.target = None
        self.confirmed_at = float("-inf")
        self.speed = 0.0

    def search_hint(self, time):
        if self.target is not None and time - self.confirmed_at <= 0.55:
            return self.target.bearing
        return None

    @staticmethod
    def depth_columns(grid):
        # Middle two rows see the rear body rather than the floor.
        return {
            col: median(distances)
            for col in range(8)
            if (distances := [grid[row * 8 + col] for row in (3, 4)
                              if isfinite(grid[row * 8 + col]) and 0.035 <= grid[row * 8 + col] <= TOF_LIMIT])
        }

    def update(self, time, camera_bearing, grid):
        columns = self.depth_columns(grid)
        nearest = min(columns.values(), default=None)
        hint = self.search_hint(time)
        mode = "stopped"
        target = None

        if camera_bearing is not None:
            # Start near the camera ray, then reject depths far from that ray's return.
            nearby = [col for col in columns if abs(column_bearing(col) - camera_bearing) <= radians(12)]
            if nearby:
                centre = min(nearby, key=lambda col: abs(column_bearing(col) - camera_bearing))
                chosen = tuple(col for col in nearby if abs(columns[col] - columns[centre]) <= 0.045)
                target = Target(camera_bearing, median(columns[col] for col in chosen), chosen)
                self.confirmed_at = time
                mode = "camera"
        elif hint is not None:
            # Only continue a fresh track with a single contiguous cluster near its old depth.
            chosen = tuple(col for col in columns if abs(column_bearing(col) - hint) <= radians(13)
                           and abs(columns[col] - self.target.gap) <= 0.065)
            if len(chosen) >= 2 and chosen[-1] - chosen[0] + 1 == len(chosen):
                bearing = sum(column_bearing(col) for col in chosen) / len(chosen)
                target = Target(bearing, median(columns[col] for col in chosen), chosen)
                mode = "tof"

        self.target = target
        # An unexpectedly close return in the forward travel corridor overrides the target.
        centre_clear = all(columns.get(col, 1.0) >= 0.10 for col in (3, 4))
        if target is None or not centre_clear or target.gap < 0.10:
            self.speed = 0.0
            return Command("stopped", 0.0, 0.0, target, nearest)
        requested_speed = min(0.28, max(0.0, 3.0 * (target.gap - TARGET_GAP)))
        if mode == "tof":
            requested_speed = min(0.085, requested_speed)
        if requested_speed > self.speed:
            self.speed = min(requested_speed, self.speed + 0.8 * DT)
        else:
            self.speed = requested_speed
        yaw_rate = min(1.4, max(-1.4, 2.7 * target.bearing))
        return Command(mode, self.speed, yaw_rate, target, nearest)


def marker_bearing(image, width, height, hint=None):
    """Find the magenta demo marker in BGRA data, checking the ToF-directed crop first."""
    if not image:
        return None
    focal_length = width / (2 * tan(CAMERA_FOV / 2))
    centre = (width - 1) / 2

    def scan(left, right):
        count = total_x = 0
        for row in range(height):
            for col in range(left, right):
                i = 4 * (row * width + col)
                blue, green, red = image[i], image[i + 1], image[i + 2]
                if red > 90 and blue > 90 and red > 1.6 * green and blue > 1.6 * green:
                    total_x += col
                    count += 1
        return atan((centre - total_x / count) / focal_length) if count >= 6 else None

    if hint is not None:
        padding = round(width * 0.18)
        search_x = round(centre - focal_length * tan(hint))
        estimate = scan(max(0, search_x - padding), min(width, search_x + padding + 1))
        if estimate is not None:
            return estimate
    return scan(0, width)


def report(command):
    target = command.target
    gap = "--" if target is None else f"{target.gap * 100:.0f} cm"
    steering = "--" if target is None else f"{degrees(target.bearing):+.0f} deg"
    return f"{command.mode.upper()} | Leader gap {gap} | Bearing {steering} | Speed {command.speed * 100:.0f} cm/s"
