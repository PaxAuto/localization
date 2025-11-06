import math
import numpy as np
from filterpy.kalman import KalmanFilter
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Quaternion, AccelStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Float64MultiArray
from mocap4r2_msgs.msg import RigidBodies


def yaw_from_quat(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class LocalizationKF(Node):
    def __init__(self):
        super().__init__("localization")

        self.optitrack_topic = self.declare_parameter("optitrack_topic", "/pose_modelcars").value
        self.rigid_body_id = int(self.declare_parameter("rigid_body_id", 4).value)
        self.rigid_body_name = str(self.declare_parameter("rigid_body_name", "").value)
        self.default_dt = float(self.declare_parameter("default_dt", 0.01).value)

        self.add_noise = bool(self.declare_parameter("add_noise", True).value)
        self.noise_pos_std = float(self.declare_parameter("noise_pos_std", 0.01).value)
        self.noise_yaw_std = float(self.declare_parameter("noise_yaw_std", 0.005).value)

        R_x = float(self.declare_parameter("R_x", 0.01).value)
        R_y = float(self.declare_parameter("R_y", 0.01).value)
        R_yaw = float(self.declare_parameter("R_yaw", 0.0005).value)
        self.R = np.diag([R_x, R_y, R_yaw])

        self.q_acc = float(self.declare_parameter("q_acc", 1.0).value)
        self.q_yaw = float(self.declare_parameter("q_yaw", 0.01).value)
        self.q_yaw_rate = float(self.declare_parameter("q_yaw_rate", 0.2).value)

        P0 = np.diag([
            float(self.declare_parameter("P0_x", 1.0).value),
            float(self.declare_parameter("P0_y", 1.0).value),
            float(self.declare_parameter("P0_vx", 1.0).value),
            float(self.declare_parameter("P0_vy", 1.0).value),
            float(self.declare_parameter("P0_ax", 1.0).value),
            float(self.declare_parameter("P0_ay", 1.0).value),
            float(self.declare_parameter("P0_yaw", 0.5).value),
            float(self.declare_parameter("P0_yaw_rate", 0.5).value),
        ])

        self.kf = KalmanFilter(dim_x=8, dim_z=3)
        self.kf.x = np.zeros((8, 1))
        self.kf.P = P0
        self.kf.H = np.array([
            [1, 0, 0, 0, 0, 0, 0, 0],
            [0, 1, 0, 0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0, 0, 1, 0],
        ], dtype=float)
        self.kf.R = self.R

        self.prev_t = None
        self.initialized_from_first_measurement = False

        self.sub = self.create_subscription(RigidBodies, self.optitrack_topic, self.mocap_cb, 50)

        self.pub_odom = self.create_publisher(Odometry, "/odom", 20)
        self.pub_acc = self.create_publisher(AccelStamped, "/accel", 20)
        self.pub_yaw_rate = self.create_publisher(Float64, "/yaw_rate", 20)
        self.pub_errors = self.create_publisher(Float64MultiArray, "/errors", 20)
        self.pub_rmse = self.create_publisher(Float64MultiArray, "/rmse", 5)

        self.err_sum_sq = np.zeros(3, dtype=float)
        self.err_count = 0

        self.get_logger().info(f"✅Localization node started")

    def log_status(self):
        self.get_logger().info(f"✅Localization node started")

    def phi(self, dt: float) -> np.ndarray:
        F = np.eye(8)
        dt2 = dt * dt
        F[0, 2] = dt
        F[1, 3] = dt
        F[0, 4] = 0.5 * dt2
        F[1, 5] = 0.5 * dt2
        F[2, 4] = dt
        F[3, 5] = dt
        F[6, 7] = dt
        return F

    def Q_matrix(self, dt: float) -> np.ndarray:
        dt2, dt3, dt4, dt5 = dt*dt, dt**3, dt**4, dt**5
        Q = np.zeros((8, 8), dtype=float)
        blk = np.array([
            [dt5/20.0, dt4/8.0, dt3/6.0],
            [dt4/8.0,  dt3/3.0, dt2/2.0],
            [dt3/6.0,  dt2/2.0, dt]
        ], dtype=float) * self.q_acc
        idx_x = [0, 2, 4]
        idx_y = [1, 3, 5]
        Q[np.ix_(idx_x, idx_x)] = blk
        Q[np.ix_(idx_y, idx_y)] = blk
        Q[6, 6] += self.q_yaw * dt
        Q[7, 7] += self.q_yaw_rate * dt
        cross = 0.5 * self.q_yaw_rate * dt2
        Q[6, 7] += cross
        Q[7, 6] += cross
        return Q

    def mocap_cb(self, msg: RigidBodies):
        target_pose = None
        for rb in msg.rigidbodies:
            name = rb.rigid_body_name
            if self.rigid_body_name and name == self.rigid_body_name:
                target_pose = rb.pose
                break
            if not self.rigid_body_name and name.isdigit() and int(name) == self.rigid_body_id:
                target_pose = rb.pose
                break
        if target_pose is None:
            return
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = target_pose
        self.pose_cb(ps)

    def pose_cb(self, msg: PoseStamped):
        t = msg.header.stamp
        now = Time(seconds=t.sec, nanoseconds=t.nanosec)
        if self.prev_t is None:
            dt = self.default_dt
        else:
            dt = max((now - self.prev_t).nanoseconds * 1e-9, 1e-4)
        self.prev_t = now
        gx = msg.pose.position.x
        gy = msg.pose.position.y
        gyaw = wrap(yaw_from_quat(msg.pose.orientation))
        if not self.initialized_from_first_measurement:
            self.kf.x[:] = 0.0
            self.kf.x[0, 0] = gx
            self.kf.x[1, 0] = gy
            self.kf.x[6, 0] = gyaw
            self.initialized_from_first_measurement = True
            self.publish_outputs(msg.header, gx, gy, gyaw, also_rmse=False)
            return
        z = np.array([[gx], [gy], [gyaw]], dtype=float)
        if self.add_noise:
            z[0, 0] += np.random.normal(0.0, self.noise_pos_std)
            z[1, 0] += np.random.normal(0.0, self.noise_pos_std)
            z[2, 0] = wrap(z[2, 0] + np.random.normal(0.0, self.noise_yaw_std))
        self.kf.F = self.phi(dt)
        self.kf.Q = self.Q_matrix(dt)
        self.kf.predict()
        self.kf.x[6, 0] = wrap(self.kf.x[6, 0])
        Hx = self.kf.H @ self.kf.x
        innov = z - Hx
        innov[2, 0] = wrap(innov[2, 0])
        z_adj = Hx + innov
        self.kf.update(z_adj)
        self.kf.x[6, 0] = wrap(self.kf.x[6, 0])
        self.publish_outputs(msg.header, gx, gy, gyaw, also_rmse=True)

    def publish_outputs(self, header, gx, gy, gyaw, also_rmse: bool):
        odom = Odometry()
        odom.header = header
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = float(self.kf.x[0, 0])
        odom.pose.pose.position.y = float(self.kf.x[1, 0])
        yaw = float(self.kf.x[6, 0])
        half = 0.5 * yaw
        odom.pose.pose.orientation.z = math.sin(half)
        odom.pose.pose.orientation.w = math.cos(half)
        odom.twist.twist.linear.x = float(self.kf.x[2, 0])
        odom.twist.twist.linear.y = float(self.kf.x[3, 0])
        try:
            P = self.kf.P
            odom.pose.covariance[0] = float(P[0, 0])
            odom.pose.covariance[7] = float(P[1, 1])
            odom.pose.covariance[35] = float(P[6, 6])
            odom.twist.covariance[0] = float(P[2, 2])
            odom.twist.covariance[7] = float(P[3, 3])
            odom.twist.covariance[35] = float(P[7, 7])
        except Exception:
            pass
        self.pub_odom.publish(odom)
        acc = AccelStamped()
        acc.header = header
        acc.accel.linear.x = float(self.kf.x[4, 0])
        acc.accel.linear.y = float(self.kf.x[5, 0])
        self.pub_acc.publish(acc)
        w = Float64()
        w.data = float(self.kf.x[7, 0])
        self.pub_yaw_rate.publish(w)
        ex = float(self.kf.x[0, 0] - gx)
        ey = float(self.kf.x[1, 0] - gy)
        e_yaw = wrap(float(self.kf.x[6, 0] - gyaw))
        err_msg = Float64MultiArray()
        err_msg.data = [ex, ey, e_yaw]
        self.pub_errors.publish(err_msg)
        if also_rmse:
            self.err_sum_sq += np.array([ex*ex, ey*ey, e_yaw*e_yaw])
            self.err_count += 1
            rmse = np.sqrt(self.err_sum_sq / max(self.err_count, 1))
            rmse_msg = Float64MultiArray()
            rmse_msg.data = rmse.tolist()
            self.pub_rmse.publish(rmse_msg)


def main():
    rclpy.init()
    node = LocalizationKF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
