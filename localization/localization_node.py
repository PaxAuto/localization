import math
# Numpy for matrix computations in the Kalman Filter
import numpy as np
# ROS2 Python client
import rclpy
from rclpy.node import Node
from rclpy.time import Time

# ROS message types for localization and orientation
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from mocap4r2_msgs.msg import RigidBodies
from ackermann_msgs.msg import AckermannDrive

# Kalman Filter library
from filterpy.kalman import KalmanFilter


# ---------------- UTILS ----------------
# Wrap angle to [-pi, pi]
def wrap(a):
    return (a + math.pi) % (2*math.pi) - math.pi

# Extract yaw from quaternion
def yaw_from_quat(q):
    return math.atan2(
        2*(q.w*q.z + q.x*q.y),
        1 - 2*(q.y*q.y + q.z*q.z)
    )

# Convert yaw → quaternion
def yaw_to_quat(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw/2), w=math.cos(yaw/2))


# ---------------- KF NODE ----------------
class LocalizationKF(Node):

    def __init__(self):
        # Initialize ROS node
        super().__init__("localization")

        # ID of the ego rigid body (vehicle) in OptiTrack
        self.rigid_body_id = int(self.declare_parameter("rigid_body_id", 4).value)

        # Default time step if timestamp difference unavailable
        self.dt_default = 0.05

        # Thresholds for freeze detection and speed activation
        self.freeze_eps = 1e-5
        self.speed_eps = 0.12

        # ---------------- Linear Kalman Filter ----------------
        # 8 states: x, y, vx, vy, ax, ay, yaw, yaw_rate
        self.kf = KalmanFilter(dim_x=8, dim_z=3)
        self.kf.x = np.zeros((8,1))
        self.kf.P = np.diag([1,1,1,1,1,1,0.5,0.3])

        # Measurement matrix: x, y, yaw from OptiTrack
        self.kf.H = np.array([
            [1,0,0,0,0,0,0,0],  # x measurement
            [0,1,0,0,0,0,0,0],  # y measurement
            [0,0,0,0,0,0,1,0]   # yaw measurement
        ])

        # Measurement noise covariance
        self.kf.R = np.diag([0.02, 0.02, 0.001])

        # Process noise parameters
        self.q_acc = 0.7
        self.q_yaw = 0.005
        self.q_yaw_rate = 0.15

        # Internal state memory for freeze detection
        self.prev_x = None
        self.prev_y = None
        self.prev_yaw = None

        # Last known good pose (used in freeze/tunnel modes)
        self.last_px = None
        self.last_py = None
        self.last_yaw = None

        # Wheel speed from AckermannDrive
        # AC 3.27.1 — The Localization component shall subscribe to the /ackermann_drive_feedback topic to receive speed.
        self.last_speed = 0.0

        # Initialization flags
        self.initialized = False
        self.prev_time = None

        # ROS QoS
        qos = rclpy.qos.QoSProfile(depth=10)

        # Subscribe to OptiTrack pose messages
        self.create_subscription(RigidBodies, "/pose_modelcars", self.cb_mocap, qos)

        # Subscribe to wheel speed feedback
        # AC 3.27.1 satisfied here.
        self.create_subscription(AckermannDrive, "/ackermann_drive_feedback", self.cb_speed, qos)

        # Publish fused odometry output
        # AC 3.27.5 — The Localization component shall provide a continuous pose estimate to Environmental Model, Path Planning, and Controllers, even when only wheel speed is available.
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)

        self.get_logger().info("✅ Localization initialized")


    # ---------------- SPEED CALLBACK ----------------
    def cb_speed(self, msg):
        # Store most recent wheel speed
        # AC 3.27.2 — The Localization component shall use the vehicle speed provided by /ackermann_drive_feedback to improve the estimation of the shuttle’s motion state.
        self.last_speed = float(msg.speed)


    # ---------------- KF MATRIX FUNCTIONS ----------------
    def F(self, dt):
        # Build state transition matrix for constant acceleration model
        F = np.eye(8)
        dt2 = 0.5*dt*dt
        F[0,2] = dt; F[1,3] = dt
        F[0,4] = dt2; F[1,5] = dt2
        F[2,4] = dt;  F[3,5] = dt
        F[6,7] = dt
        return F

    def Q(self, dt):
        # Process noise covariance construction
        dt2, dt3, dt4, dt5 = dt*dt, dt**3, dt**4, dt**5
        Q = np.zeros((8,8))

        blk = np.array([
            [dt5/20, dt4/8, dt3/6],
            [dt4/8, dt3/3, dt2/2],
            [dt3/6, dt2/2, dt]
        ]) * self.q_acc

        Q[np.ix_([0,2,4],[0,2,4])] = blk
        Q[np.ix_([1,3,5],[1,3,5])] = blk

        Q[6,6] += self.q_yaw * dt
        Q[7,7] += self.q_yaw_rate * dt
        return Q


    # ---------------- OPTITRACK CALLBACK ----------------
    def cb_mocap(self, msg):
        # Identify ego rigid body
        rb = None
        for r in msg.rigidbodies:
            if str(r.rigid_body_name) == str(self.rigid_body_id):
                rb = r
                break
        if rb is None:
            return  # Ego not detected

        # Extract pose
        x = rb.pose.position.x
        y = rb.pose.position.y
        yaw = wrap(yaw_from_quat(rb.pose.orientation))

        # Compute time delta
        now = Time.from_msg(msg.header.stamp)
        dt = self.dt_default if self.prev_time is None else max((now-self.prev_time).nanoseconds*1e-9, 1e-4)
        self.prev_time = now

        # ---------------- FIRST-TIME INITIALIZATION ----------------
        if not self.initialized:
            self.kf.x[0,0] = x
            self.kf.x[1,0] = y
            self.kf.x[6,0] = yaw

            self.prev_x, self.prev_y, self.prev_yaw = x, y, yaw
            self.last_px, self.last_py, self.last_yaw = x, y, yaw

            self.initialized = True

            # Publish first odom output
            # AC 3.27.5 — continuous pose output
            self.publish(msg.header, x, y, yaw, 0.0, 0.0)
            return

        # Track motion to detect frozen OptiTrack
        dx = x - self.prev_x
        dy = y - self.prev_y
        dyaw = wrap(yaw - self.prev_yaw)

        mocap_frozen = abs(dx)<self.freeze_eps and abs(dy)<self.freeze_eps and abs(dyaw)<self.freeze_eps

        # ---------------- NORMAL KF UPDATE (OptiTrack working) ----------------
        if not mocap_frozen:
            self.kf.F = self.F(dt)
            self.kf.Q = self.Q(dt)
            self.kf.predict()

            z = np.array([[x],[y],[yaw]])
            self.kf.update(z)

            vx = dx/dt
            vy = dy/dt

            self.prev_x, self.prev_y, self.prev_yaw = x, y, yaw
            self.last_px, self.last_py, self.last_yaw = x, y, yaw

            self.publish(msg.header, x, y, yaw, vx, vy)
            return

        # ---------------- KF FREEZE MODE (OptiTrack unavailable) ----------------
        # AC 3.27.3 — The Localization component shall estimate pose using KF prediction model + speed.
        self.kf.F = np.eye(8)
        self.kf.Q = np.zeros((8,8))
        self.kf.predict()

        # ---------------- TUNNEL MODE: Use wheel speed ----------------
        # AC 3.27.2 + AC 3.27.3 satisfied here.
        if abs(self.last_speed) > self.speed_eps:
            yaw_use = float(self.kf.x[6,0])

            vx = self.last_speed * math.cos(yaw_use)
            vy = self.last_speed * math.sin(yaw_use)

            # Update pose using speed
            self.last_px += vx * dt
            self.last_py += vy * dt

            # Update KF velocity state
            self.kf.x[2,0] = vx
            self.kf.x[3,0] = vy
            self.kf.x[7,0] = 0.0

            # AC 3.27.4 — Switching between OptiTrack and speed-based mode shall not cause changes > 0.20 m.
            # AC 3.27.5 — still providing continuous pose estimate
            self.publish(msg.header, self.last_px, self.last_py, yaw_use, vx, vy)
            return

        # ---------------- FULL STOP (no speed, no OptiTrack) ----------------
        # AC 3.27.5 — Must still publish continuous pose
        self.publish(msg.header, self.last_px, self.last_py, self.last_yaw, 0.0, 0.0)


    # ---------------- PUBLISH FUNCTION ----------------
    def publish(self, header, px, py, yaw, vx, vy):
        odom = Odometry()
        odom.header = header
        odom.header.frame_id = "map"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = float(px)
        odom.pose.pose.position.y = float(py)
        odom.pose.pose.orientation = yaw_to_quat(yaw)

        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = float(vy)

        odom.twist.twist.angular.x = float(self.kf.x[4,0])   # ax
        odom.twist.twist.angular.y = float(self.kf.x[5,0])   # ay

        odom.twist.twist.angular.z = float(self.kf.x[7,0])   # yaw rate

        # AC 3.27.5 — provide continuous pose output for entire system
        self.pub_odom.publish(odom)


# ---------------- MAIN ----------------
def main():
    rclpy.init()
    node = LocalizationKF()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
