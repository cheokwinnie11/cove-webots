"""Webots entry point for the CoVe 3.0 demonstration world."""

from controller import Supervisor

from fusion import (
    END_TIME, START_FOLLOWER, STEP_MS, Follower, leader_pose,
    marker_bearing, marker_hidden, report,
)


def set_pose(node, pose):
    node.getField("translation").setSFVec3f([pose.x, pose.y, 0.0])
    node.getField("rotation").setSFRotation([0.0, 0.0, 1.0, pose.yaw])


def main():
    robot = Supervisor()
    camera = robot.getDevice("leader camera")
    tof = robot.getDevice("tof grid")
    camera.enable(STEP_MS)
    tof.enable(STEP_MS)
    leader = robot.getFromDef("LEADER")
    follower = robot.getSelf()
    marker = robot.getFromDef("MARKER_MATERIAL")
    marker_color = marker.getField("emissiveColor")
    marker_base = marker.getField("baseColor")
    pose = START_FOLLOWER
    control = Follower()
    ticks = 0

    while robot.step(STEP_MS) != -1:
        time = ticks * STEP_MS / 1000
        depths = tof.getRangeImage()
        if depths is not None and len(depths) == 64:
            direction = marker_bearing(camera.getImage(), camera.getWidth(), camera.getHeight(),
                                       control.search_hint(time))
            command = control.update(time, direction, depths)
            robot.setLabel(0, report(command), 0.02, 0.03, 0.06, 0xEBEFF5, 0.05, "Arial")
            if ticks % 4 == 0:
                print(f"{time:5.2f}s  {report(command)}")
            pose = pose.advance(command.speed, command.yaw_rate)
            set_pose(follower, pose)

        ticks += 1
        time = ticks * STEP_MS / 1000
        set_pose(leader, leader_pose(time))
        shown = [1.0, 0.04, 0.67] if not marker_hidden(time) else [0.0, 0.0, 0.0]
        marker_color.setSFColor(shown)
        marker_base.setSFColor(shown)
        if time > END_TIME:
            robot.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)


if __name__ == "__main__":
    main()
