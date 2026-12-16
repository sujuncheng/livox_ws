"""Run via bash tests/run_offline.sh in a disposable Noetic workspace."""
from contextlib import contextmanager, ExitStack
import math
import os
import signal
from pathlib import Path
import socket
import subprocess
import sys
import time

import rospy
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from mavros_msgs.msg import CompanionProcessStatus
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2

sys.path.insert(0, str(Path.cwd() / "scripts"))
from check_sensors import check_streams


def wait_for(condition, message, seconds=6):
    deadline = time.monotonic() + seconds
    while not condition():
        if time.monotonic() >= deadline:
            raise AssertionError(message)
        time.sleep(0.02)


@contextmanager
def process(name, *cmd, **options):
    with open(name + ".log", "w") as log:
        p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, **options)
        try:
            yield p
        finally:
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
                    raise


def checks():
    good = [(i / 200, 100 + i / 200) for i in range(241)]
    scans = good[::20]
    check_streams(scans, good, 1.2, 101.2)
    for hz in (135, 145, 150, 151.5):
        samples = [(i / hz, 100 + i / hz) for i in range(int(1.2 * hz) + 1)]
        _, measured = check_streams(scans, samples, 1.2, 101.2)
        assert math.isclose(measured, hz), measured
    slow = [(i / 134, 100 + i / 134) for i in range(161)]
    check_streams(scans, good[::2], 1.2, 101.2, True)
    for values, ignore in [(slow, False), (good[::2], False), ([], True), (good[:-2]+good[-1:]*2, True),
                           (good[:100]+good[120:], True), (good[:-20], True)]:
        try:
            check_streams(scans, values, 1.2, 101.2, ignore)
        except ValueError:
            continue
        raise AssertionError("Bad IMU passed preflight")
    with open("driver.log", "w") as log:
        for config in (None, "{}", '{"lidar_summary_info":{"lidar_type":0}}',
                       '{"lidar_summary_info":{"lidar_type":8},"lidar_configs":[{"ip":"invalid"}]}'):
            path = Path.cwd() / "bad-config.json"
            if config is None:
                path = Path.cwd() / "missing.json"
            else:
                path.write_text(config)
            rospy.set_param("/user_config_path", str(path))
            result = subprocess.run(["devel/lib/livox_ros_driver2/livox_ros_driver2_node"],
                                    stdout=log, stderr=subprocess.STDOUT, timeout=6)
            assert result.returncode == 1, (config, result.returncode)
    print("PASS preflight and driver configuration checks", flush=True)


def driver():
    config = Path.cwd() / "mock.json"
    config.write_text('{"lidar_summary_info":{"lidar_type":8},"lidar_configs":[{"ip":"127.0.0.1"}]}')
    rospy.set_param("/user_config_path", str(config))
    rospy.set_param("/xfer_format", 1)
    clouds, motion = [], []
    lidar = rospy.Subscriber("/livox/lidar", CustomMsg, clouds.append)
    imu = rospy.Subscriber("/livox/imu", Imu, motion.append)
    for name in ("silent", "streaming"):
        env = os.environ.copy()
        env.pop("TEST_LIVOX_STREAM", None)
        if name == "streaming":
            env["TEST_LIVOX_STREAM"] = "1"
        with process(name, "devel/lib/livox_ros_driver2/livox_driver_offline", env=env) as proc:
            if name == "silent":
                time.sleep(1)
                assert not clouds and not motion
            else:
                wait_for(lambda: len(clouds) > 2 and motion, "mock device")
                assert motion[-1].linear_acceleration.z == 1
                for c in list(clouds):
                    assert c.timebase == c.header.stamp.to_nsec() and c.timebase > 0
                    assert len(c.points) == c.point_num and c.point_num >= 2
                    assert all(pt.x == (i % 2) + 1 for i, pt in enumerate(c.points))
                    assert c.points[1].offset_time == 50000
            assert proc.poll() is None
            proc.send_signal(signal.SIGINT)
            assert proc.wait(timeout=4) == 0
    lidar.unregister()
    imu.unregister()
    print("PASS driver idle shutdown, packet decoding, streaming shutdown", flush=True)


def bridge():
    out, states = [], []
    status = rospy.Subscriber("/mavros/companion_process/status", CompanionProcessStatus,
                              lambda msg: states.append(msg.state))
    odom = rospy.Subscriber("/mavros/odometry/out", Odometry, out.append)
    pub = rospy.Publisher("/Odometry", Odometry, queue_size=20)

    def sample():
        msg = Odometry()
        msg.header.stamp = rospy.Time.now()
        msg.pose.pose.orientation.w = 2
        return msg

    with process("bridge", "roslaunch", "--wait", "px4_realsense_bridge", "bridge_lidar.launch"):
        wait_for(lambda: all(t.get_num_connections() for t in (pub, status, odom)), "bridge")
        valid = sample()
        pub.publish(valid)
        wait_for(lambda: out and states and states[-1] == 4, "valid odometry")
        assert out[0].pose.pose.orientation.w == 1 and math.isnan(out[0].twist.twist.linear.x)
        pub.publish(valid)
        for stamp in (rospy.Time(), rospy.Time.now()-rospy.Duration(2),
                      rospy.Time.now()+rospy.Duration(2)):
            bad = sample()
            bad.header.stamp = stamp
            pub.publish(bad)
        for index, value in [(0, math.nan), (12, math.inf), (35, math.nan), (7, -1)]:
            bad = sample()
            bad.pose.covariance[index] = value
            pub.publish(bad)
        bad = sample()
        bad.pose.pose.orientation.w = 0
        pub.publish(bad)
        bad = sample()
        bad.pose.pose.position.x = math.nan
        pub.publish(bad)
        time.sleep(0.2)
        assert len(out) == 1, "invalid odometry forwarded"
        pub.publish(sample())
        wait_for(lambda: len(out) == 2 and states[-1] == 4, "bridge recovery")
        wait_for(lambda: states[-1] == 8, "missing timeout", 1.0)
        pub.publish(sample())
        wait_for(lambda: len(out) == 3 and states[-1] == 4, "watchdog recovery")
    for t in (pub, status, odom):
        t.unregister()
    print("PASS bridge rejection, watchdog and recovery", flush=True)


def scan(dx=0):
    msg = CustomMsg()
    msg.header.frame_id = "livox_frame"
    for i in range(1801):
        j = i // 3
        a, b = (j % 20 - 10) * 0.25, (j // 20 % 10 - 5) * 0.3
        x, y, z = ((3., a, b), (a, -3., b), (a, b, -2.))[j // 200 % 3]
        msg.points.append(CustomPoint(i * 55000, x+dx, y, z, 20, 0, i % 4))
    msg.point_num = len(msg.points)
    return msg


def pipeline(calibration, imu_hz):
    result = Path("src/LiDAR_IMU_Init/result/Initialization_result.txt")
    if calibration:
        result.write_text("previous")
        pkg, launch, topic = "lidar_imu_init", "livox_mid360.launch", "/aft_mapped_to_init"
    else:
        pkg, launch, topic = "fast_lio", "mapping_mid360.launch", "/Odometry"
    imu = rospy.Publisher("/mavros/imu/data_raw", Imu, queue_size=100)
    lidar = rospy.Publisher("/livox/lidar", CustomMsg, queue_size=10)
    messages, bodies = [], []
    odom = rospy.Subscriber(topic, Odometry, messages.append)
    body = rospy.Subscriber("/cloud_registered_body", PointCloud2,
                            lambda m: bodies.append(m.header.stamp.to_sec()))
    normal, distant = scan(), scan(30)
    with process(pkg, "roslaunch", "--wait", pkg, launch) as node, ExitStack() as stack:
        if calibration:
            preflight = stack.enter_context(process("preflight", sys.executable, "scripts/check_sensors.py"))
            wait_for(lambda: imu.get_num_connections() >= 2 and lidar.get_num_connections() >= 2,
                     "preflight subscriptions")
        wait_for(lambda: all(t.get_num_connections() for t in (imu, lidar, odom)), pkg)
        bad = scan()
        bad.point_num += 1
        bad.header.stamp = rospy.Time.now()
        lidar.publish(bad)
        t0 = time.time()
        for i in range(31):
            t = t0 + i * 0.1
            for k in range(imu_hz // 10):
                stamp = t + k / imu_hz
                time.sleep(max(0, stamp-time.time()))
                if not calibration and i in (10, 11, 21, 22):
                    continue
                m = Imu()
                m.header.stamp = rospy.Time.from_sec(stamp)
                m.linear_acceleration.z = 9.81
                imu.publish(m)
            cloud = distant if not calibration and i in (15, 16) else normal
            start = t - 0.4 if not calibration and i == 22 else t
            cloud.header.stamp = rospy.Time.from_sec(start)
            cloud.timebase = cloud.header.stamp.to_nsec()
            lidar.publish(cloud)
        time.sleep(0.25)
        assert node.poll() is None, pkg + " exited"
        if calibration:
            assert preflight.wait(timeout=3) == 0, "preflight rejected nominal streams"
        stamps = [m.header.stamp.to_sec() for m in messages]
        assert len(stamps) >= 10 and all(a < b for a, b in zip(stamps, stamps[1:])), stamps
        assert all(math.isfinite(x) and x >= 0 for m in messages for x in m.pose.covariance[::7])
        if not calibration:
            for source in (stamps, bodies):
                frames = [round((t - t0 - 0.099) * 10) for t in source]
                assert not {10, 11, 15, 16, 21, 22}.intersection(frames), frames
                assert all(any(a <= i <= b for i in frames)
                           for a, b in [(4, 9), (12, 14), (17, 20), (24, 29)]), frames
    if calibration:
        assert result.read_text() == "previous", "calibration overwrote prior result"
    for t in (imu, lidar, odom, body):
        t.unregister()
    print("PASS", pkg, imu_hz, "Hz IMU,", len(messages), "odometry messages", flush=True)


def main():
    work = Path.cwd()
    if work.parent != Path("/tmp") or not work.name.startswith("livox-test.") or not __debug__:
        raise RuntimeError("Use bash tests/run_offline.sh")
    for pkg, folder in [("fast_lio", "FAST_LIO"), ("lidar_imu_init", "LiDAR_IMU_Init")]:
        found = subprocess.check_output(["rospack", "find", pkg], text=True).strip()
        assert Path(found).resolve() == work / "src" / folder
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = str(sock.getsockname()[1])
    os.environ.pop("ROS_HOSTNAME", None)
    os.environ.update(ROS_IP="127.0.0.1", ROS_MASTER_URI="http://127.0.0.1:"+port,
                      ROS_HOME=str(work / ".ros"))
    with process("master", "rosmaster", "--core", "-p", port) as master:
        time.sleep(1)
        assert master.poll() is None
        rospy.init_node("offline_check")
        try:
            rospy.set_param("/run_id", Path("/proc/sys/kernel/random/uuid").read_text().strip())
            checks()
            driver()
            bridge()
            for hz in (150, 200):
                pipeline(False, hz)
                pipeline(True, hz)
        finally:
            rospy.signal_shutdown("finished")


if __name__ == "__main__":
    main()
