# CoVe 3.0 camera and ToF following

Open `worlds/cove_follow_turn.wbt` in Webots R2025a or newer with Python 3.10 or newer configured, then press Play. The world pauses after roughly 10 seconds. Use the camera and range-finder overlays on the follower to inspect the sensor images. The follower reports its tracking mode, selected gap, bearing, and speed in the world and console.

The leader follows a straight path into a 65° bend. A side obstacle can give a closer depth than the leader. The follower uses the marker position to steer and select matching depth zones. During a short marker dropout, it uses a recent matching depth cluster to steer slowly and focuses the next camera search there. A longer dropout makes it stop and wait to reacquire the leader.

- The Webots camera detects a magenta panel as a stand-in for your real marker detector.
- The 8×8 depth camera is a proxy for the VL53L7CX, with ideal camera-to-ToF alignment.
- Chassis motion is kinematic. Use the result to explain sensor association and control decisions. Test wheel dynamics, calibration, reflections, latency, and failure limits on the real car.
- Run `python replay.py` from this directory to reproduce the headless geometry test. It uses the same controller with synthetic sensor inputs and does not require Webots.
