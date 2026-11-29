"""Runs the pick-and-place task.

mode:=joint_states  -> publishes /joint_states directly (RViz only, no controllers)
mode:=controller    -> sends one JointTrajectory to /arm_controller/joint_trajectory (Gazebo)
The box marker is positioned from the arm's MEASURED joint states (/joint_states): it attaches
only after the gripper fingers have closed on it and is released only after they open again.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker
from .kinematics import JOINT_NAMES, FINGER_NAMES, ALL_JOINT_NAMES, fk
from .planner import plan, save_results, PICK_XY, PLACE_XY, CUBE
from .box import BoxTracker, WAITING


class PickPlace(Node):
    def __init__(self):
        super().__init__("pick_place")
        self.declare_parameter("mode", "joint_states")
        self.declare_parameter("loop", True)
        self.declare_parameter("results_dir", "~/arm_results")
        self.declare_parameter("attach_tolerance", 0.012)
        self.mode = self.get_parameter("mode").value
        self.loop = self.get_parameter("loop").value

        self.p = plan()
        out = save_results(self.p, self.get_parameter("results_dir").value)
        self.get_logger().info(
            f"Plan ready: {self.p['t'][-1]:.1f}s, max IK error {self.p['max_ik_err_mm']:.4f} mm "
            f"(results in {out})")

        self.box = BoxTracker(self.get_parameter("attach_tolerance").value)
        self.tip = self.box.home_tool.copy()
        self.marker_pub = self.create_publisher(Marker, "/visualization_marker", 10)
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, 10)

        self.t0 = self.get_clock().now()
        self.sent = False
        self.ready_at = None
        if self.mode == "joint_states":
            self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
            self.create_timer(self.p["dt"], self.tick_joint_states)
        else:
            self.traj_pub = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
            self.create_timer(0.1, self.tick_controller)
        self.create_timer(0.04, self.publish_markers)

    def on_joint_states(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        try:
            q = np.array([msg.position[idx[n]] for n in JOINT_NAMES])
        except (KeyError, IndexError):
            return
        self.tip = fk(q)[:3, 3]
        try:
            g = float(np.mean([msg.position[idx[n]] for n in FINGER_NAMES]))
        except (KeyError, IndexError):
            g = 0.0
        before = self.box.state
        done = self.box.update(self.tip, g)
        if self.box.state != before:
            self.publish_markers()
        if done:
            self.get_logger().info("Cycle finished")
            if self.mode == "controller" and self.loop:
                self.sent = False
                self.ready_at = None

    def marker(self, mid, mtype, xyz, size, rgba, frame="base_link"):
        m = Marker()
        m.header.frame_id = frame
        m.ns, m.id, m.type, m.action = "pick_place", mid, mtype, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = [float(v) for v in xyz]
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = size
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def publish_markers(self):
        px, py = PICK_XY
        qx, qy = PLACE_XY
        self.marker_pub.publish(self.marker(1, Marker.CYLINDER, (px, py, 0.002), (0.12, 0.12, 0.004), (0.2, 0.8, 0.3, 0.6)))
        self.marker_pub.publish(self.marker(2, Marker.CYLINDER, (qx, qy, 0.002), (0.12, 0.12, 0.004), (0.2, 0.5, 1.0, 0.6)))
        frame, xyz = self.box.attachment(self.tip)
        self.marker_pub.publish(self.marker(0, Marker.CUBE, xyz, (CUBE,) * 3, (0.9, 0.2, 0.2, 1.0), frame))

    def tick_joint_states(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        total = self.p["t"][-1] + 1.0
        t = (t % total) if self.loop else min(t, self.p["t"][-1])
        i = min(int(t / self.p["dt"]), len(self.p["t"]) - 1)
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ALL_JOINT_NAMES
        g = float(self.p["g"][i])
        js.position = self.p["q"][i].tolist() + [g, g]
        self.js_pub.publish(js)

    def tick_controller(self):
        if self.sent or self.box.state != WAITING:
            return
        if self.traj_pub.get_subscription_count() == 0:
            return
        if self.ready_at is None:
            self.ready_at = self.get_clock().now()
            return
        if (self.get_clock().now() - self.ready_at).nanoseconds > 3e9:
            self.send_trajectory()

    def send_trajectory(self):
        step = 5
        t, dt = self.p["t"], self.p["dt"]
        q = np.column_stack([self.p["q"], self.p["g"], self.p["g"]])
        vel = np.gradient(q, dt, axis=0)
        msg = JointTrajectory()
        msg.joint_names = ALL_JOINT_NAMES
        for i in range(step, len(t), step):
            pt = JointTrajectoryPoint()
            pt.positions = q[i].tolist()
            pt.velocities = vel[i].tolist()
            sec = float(t[i])
            pt.time_from_start = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))
            msg.points.append(pt)
        self.traj_pub.publish(msg)
        self.sent = True
        self.get_logger().info(f"Trajectory sent ({len(msg.points)} points)")


def main():
    rclpy.init()
    node = PickPlace()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
