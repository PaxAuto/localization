

import math  # Standard math utilities 
import numpy as np  # Numerical arrays and linear algebra

from filterpy.kalman import KalmanFilter  # FilterPy's Kalman Filter class

import rclpy  # ROS 2 Python client library
from rclpy.node import Node  # Base class for creating ROS 2 nodes
from rclpy.time import Time  # ROS 2 time utilities

# ROS message types used by this node
from geometry_msgs.msg import PoseStamped, Quaternion, AccelStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Float64MultiArray
from mocap4r2_msgs.msg import RigidBodies


def yaw_from_quat(q: Quaternion) -> float:
    """Extract yaw (Z) from quaternion ."""
    # Intermediate terms used by yaw extraction formula
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    # atan2 returns yaw in radians in [-pi, pi]
    return math.atan2(siny_cosp, cosy_cosp)


def wrap(a: float) -> float:
    """Wrap angle to [-pi, pi]."""
    # Shift by pi, mod by 2*pi, then shift back to center around 0
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class LocalizationKF(Node):
    """
    Linear Kalman Filter with state:
      x = [x, y, vx, vy, ax, ay, yaw, yaw_rate]^T
    Measurement:
      z = [x, y, yaw]^T  (from OptiTrack RigidBodies)
    Models:
      - Constant-acceleration in x,y
      - Constant yaw-rate for heading
    """

    def __init__(self):
        # Initialize a ROS 2 node named "localization"
        super().__init__("localization")

        # ---------------- Parameters (externally configurable)
        # Topic to subscribe to for OptiTrack rigid body poses
        self.optitrack_topic = self.declare_parameter("optitrack_topic", "/pose_modelcars").value
        # Numeric rigid body id (used if name isn't provided)
        self.rigid_body_id = int(self.declare_parameter("rigid_body_id", 4).value)
        # Preferred exact rigid body name (takes priority over numeric id)
        self.rigid_body_name = str(self.declare_parameter("rigid_body_name", "").value)
        # Fallback dt (seconds) if first message or timestamp is invalid
        self.default_dt = float(self.declare_parameter("default_dt", 0.01).value)

        # Artificial measurement noise (for evaluation)
        # Toggle to add synthetic measurement noise
        self.add_noise = bool(self.declare_parameter("add_noise", True).value)
        # Std dev for position noise (meters)
        self.noise_pos_std = float(self.declare_parameter("noise_pos_std", 0.01).value)
        # Std dev for yaw noise (radians)
        self.noise_yaw_std = float(self.declare_parameter("noise_yaw_std", 0.005).value)

        # Measurement covariance R (diagonal matrix)
        # Variance for x measurement (m^2)
        R_x = float(self.declare_parameter("R_x", 0.01).value)
        # Variance for y measurement (m^2)
        R_y = float(self.declare_parameter("R_y", 0.01).value)
        # Variance for yaw measurement (rad^2)
        R_yaw = float(self.declare_parameter("R_yaw", 0.0005).value)
        # Assemble measurement covariance matrix
        self.R = np.diag([R_x, R_y, R_yaw])

        # Process noise spectral densities
        # Driving noise for CA model in x/y
        self.q_acc = float(self.declare_parameter("q_acc", 1.0).value)
        # Yaw random walk diffusion
        self.q_yaw = float(self.declare_parameter("q_yaw", 0.01).value)
        # Yaw-rate diffusion
        self.q_yaw_rate = float(self.declare_parameter("q_yaw_rate", 0.2).value)

        # Initial covariance P0 (diagonal) for the 8D state
        P0 = np.diag([
            float(self.declare_parameter("P0_x", 1.0).value),        # var(x)
            float(self.declare_parameter("P0_y", 1.0).value),        # var(y)
            float(self.declare_parameter("P0_vx", 1.0).value),       # var(vx)
            float(self.declare_parameter("P0_vy", 1.0).value),       # var(vy)
            float(self.declare_parameter("P0_ax", 1.0).value),       # var(ax)
            float(self.declare_parameter("P0_ay", 1.0).value),       # var(ay)
            float(self.declare_parameter("P0_yaw", 0.5).value),      # var(yaw)
            float(self.declare_parameter("P0_yaw_rate", 0.5).value), # var(yaw_rate)
        ])

        # ---------------- Kalman Filter setup
        # Create a Kalman filter with 8 states and 3 measurements
        self.kf = KalmanFilter(dim_x=8, dim_z=3)
        # Initialize the state vector to zeros (column vector shape)
        self.kf.x = np.zeros((8, 1))
        # Set initial covariance
        self.kf.P = P0
        # Measurement matrix: extract [x, y, yaw] from the state
        self.kf.H = np.array([
            [1, 0, 0, 0, 0, 0, 0, 0],  # measures x
            [0, 1, 0, 0, 0, 0, 0, 0],  # measures y
            [0, 0, 0, 0, 0, 0, 1, 0],  # measures yaw
        ], dtype=float)
        # Set measurement covariance
        self.kf.R = self.R

        # Previous timestamp for dt computation (None until first message)
        self.prev_t = None
        # Whether we've seeded initial state from the first measurement
        self.initialized_from_first_measurement = False

        # ---------------- I/O
        # Subscribe to the OptiTrack rigid bodies topic
        self.sub = self.create_subscription(RigidBodies, self.optitrack_topic, self.mocap_cb, 50)

        # Publishers for results and diagnostics
        self.pub_odom = self.create_publisher(Odometry, "/odom", 20)
        self.pub_acc = self.create_publisher(AccelStamped, "/accel", 20)
        self.pub_yaw_rate = self.create_publisher(Float64, "/yaw_rate", 20)
        self.pub_errors = self.create_publisher(Float64MultiArray, "/errors", 20)
        self.pub_rmse = self.create_publisher(Float64MultiArray, "/rmse", 5)

        # Running RMSE accumulators: sum of squares and count for [x, y, yaw]
        self.err_sum_sq = np.zeros(3, dtype=float)
        self.err_count = 0

        # ---------- Simple startup log (prints once at start)
        self.get_logger().info(f"✅Localization node started")


    # Periodic logger callback used by the timer above
    def log_status(self):
        # Keep the message identical to your desired text each time
        self.get_logger().info(f"✅Localization node started")

    # ---------------- Model matrices
    def phi(self, dt: float) -> np.ndarray:
        """Build the discrete-time state transition matrix F for dt."""
        F = np.eye(8)       # Start with identity
        dt2 = dt * dt       # dt squared

        # Position updates from velocity (x,y)
        F[0, 2] = dt
        F[1, 3] = dt

        # Position updates from acceleration (x,y)
        F[0, 4] = 0.5 * dt2
        F[1, 5] = 0.5 * dt2

        # Velocity updates from acceleration (x,y)
        F[2, 4] = dt
        F[3, 5] = dt

        # Yaw update from yaw_rate
        F[6, 7] = dt

        return F  # Return the 8x8 transition matrix

    def Q_matrix(self, dt: float) -> np.ndarray:
        """Build the process noise covariance Q as a function of dt."""
        dt2, dt3, dt4, dt5 = dt*dt, dt**3, dt**4, dt**5  # Powers of dt for CA model
        Q = np.zeros((8, 8), dtype=float)  # Initialize 8x8 zero matrix

        # 1D constant-acceleration (CA) block for position/velocity/acceleration
        blk = np.array([
            [dt5/20.0, dt4/8.0, dt3/6.0],
            [dt4/8.0,  dt3/3.0, dt2/2.0],
            [dt3/6.0,  dt2/2.0, dt]
        ], dtype=float) * self.q_acc  # Scale by acceleration noise intensity

        # Indices for x and y subspaces: [pos, vel, acc]
        idx_x = [0, 2, 4]
        idx_y = [1, 3, 5]

        # Insert CA block for x
        Q[np.ix_(idx_x, idx_x)] = blk
        # Insert CA block for y
        Q[np.ix_(idx_y, idx_y)] = blk

        # Yaw and yaw_rate diffusion terms
        Q[6, 6] += self.q_yaw * dt          # yaw random walk
        Q[7, 7] += self.q_yaw_rate * dt     # yaw_rate random walk

        # Cross-correlation between yaw and yaw_rate
        cross = 0.5 * self.q_yaw_rate * dt2
        Q[6, 7] += cross
        Q[7, 6] += cross

        return Q  # Return the 8x8 process noise matrix

    # ---------------- Data path
    def mocap_cb(self, msg: RigidBodies):
        """Select the target rigid body by exact name (if set) or by numeric id."""
        target_pose = None  # Will hold the selected pose (if found)

        # Iterate over all rigid bodies in the incoming message
        for rb in msg.rigidbodies:
            name = rb.rigid_body_name  # Name as provided by mocap

            # If a name is specified and matches exactly, use it
            if self.rigid_body_name and name == self.rigid_body_name:
                target_pose = rb.pose
                break

            # If no name is set, allow numeric string equal to the configured id
            if not self.rigid_body_name and name.isdigit() and int(name) == self.rigid_body_id:
                target_pose = rb.pose
                break

        # If nothing matched, skip this message
        if target_pose is None:
            return

        # Build a PoseStamped using the mocap header and the selected pose
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = target_pose

        # Process the pose through the KF pipeline
        self.pose_cb(ps)

    def pose_cb(self, msg: PoseStamped):
        """Handle a PoseStamped: compute dt, run predict/update, publish outputs."""
        # -------- timing
        t = msg.header.stamp  # Extract ROS stamp
        now = Time(seconds=t.sec, nanoseconds=t.nanosec)  # Convert to rclpy Time
        # Use default dt for first callback; otherwise compute delta time
        if self.prev_t is None:
            dt = self.default_dt
        else:
            dt = max((now - self.prev_t).nanoseconds * 1e-9, 1e-4)  # Clamp to avoid zero dt
        self.prev_t = now  # Store current time for next cycle

        # -------- ground-truth pose (from mocap measurement)
        gx = msg.pose.position.x  # Measured x
        gy = msg.pose.position.y  # Measured y
        gyaw = wrap(yaw_from_quat(msg.pose.orientation))  # Measured yaw (wrapped)

        # -------- initialize state on first measurement
        if not self.initialized_from_first_measurement:
            self.kf.x[:] = 0.0            # Reset state vector
            self.kf.x[0, 0] = gx          # Seed x
            self.kf.x[1, 0] = gy          # Seed y
            self.kf.x[6, 0] = gyaw        # Seed yaw
            self.initialized_from_first_measurement = True  # Mark initialized
            self.publish_outputs(msg.header, gx, gy, gyaw, also_rmse=False)  # Publish without RMSE
            return  # Skip update on the very first measurement

        # -------- build measurement vector z (optionally with synthetic noise)
        z = np.array([[gx], [gy], [gyaw]], dtype=float)  # 3x1 measurement
        if self.add_noise:
            z[0, 0] += np.random.normal(0.0, self.noise_pos_std)   # Noisy x
            z[1, 0] += np.random.normal(0.0, self.noise_pos_std)   # Noisy y
            z[2, 0] = wrap(z[2, 0] + np.random.normal(0.0, self.noise_yaw_std))  # Noisy yaw (wrapped)

        # -------- predict step
        self.kf.F = self.phi(dt)       # Update state transition for current dt
        self.kf.Q = self.Q_matrix(dt)  # Update process noise for current dt
        self.kf.predict()              # Propagate state and covariance
        self.kf.x[6, 0] = wrap(self.kf.x[6, 0])  # Keep yaw normalized

        # -------- innovation with proper angle wrapping
        Hx = self.kf.H @ self.kf.x     # Predicted measurement from current state
        innov = z - Hx                 # Innovation (measurement residual)
        innov[2, 0] = wrap(innov[2, 0])  # Wrap yaw residual

        # Adjust measurement so FilterPy uses the wrapped innovation internally
        z_adj = Hx + innov             # Equivalent "wrapped" measurement
        self.kf.update(z_adj)          # Correction step
        self.kf.x[6, 0] = wrap(self.kf.x[6, 0])  # Normalize yaw after update

        # -------- publish outputs and update RMSE
        self.publish_outputs(msg.header, gx, gy, gyaw, also_rmse=True)

    # ---------------- Publishing
    def publish_outputs(self, header, gx, gy, gyaw, also_rmse: bool):
        """Publish odometry, acceleration, yaw-rate, and error metrics."""
        # Build Odometry message
        odom = Odometry()
        odom.header = header                 # Timestamp/frame from input
        odom.child_frame_id = "base_link"    # Child frame id

        # Pose (x, y)
        odom.pose.pose.position.x = float(self.kf.x[0, 0])
        odom.pose.pose.position.y = float(self.kf.x[1, 0])

        # Orientation from yaw (planar: z,w of quaternion)
        yaw = float(self.kf.x[6, 0])
        half = 0.5 * yaw
        odom.pose.pose.orientation.z = math.sin(half)
        odom.pose.pose.orientation.w = math.cos(half)

        # Linear velocities (vx, vy)
        odom.twist.twist.linear.x = float(self.kf.x[2, 0])
        odom.twist.twist.linear.y = float(self.kf.x[3, 0])

        # Fill some covariance entries for convenience (try-except in case P not ready)
        try:
            P = self.kf.P
            odom.pose.covariance[0] = float(P[0, 0])    # var(x)
            odom.pose.covariance[7] = float(P[1, 1])    # var(y)
            odom.pose.covariance[35] = float(P[6, 6])   # var(yaw)
            odom.twist.covariance[0] = float(P[2, 2])   # var(vx)
            odom.twist.covariance[7] = float(P[3, 3])   # var(vy)
            odom.twist.covariance[35] = float(P[7, 7])  # var(yaw_rate)
        except Exception:
            pass  # If anything goes wrong, skip covariance filling

        # Publish odometry
        self.pub_odom.publish(odom)

        # Publish acceleration estimate
        acc = AccelStamped()
        acc.header = header
        acc.accel.linear.x = float(self.kf.x[4, 0])
        acc.accel.linear.y = float(self.kf.x[5, 0])
        self.pub_acc.publish(acc)

        # Publish yaw rate estimate
        w = Float64()
        w.data = float(self.kf.x[7, 0])
        self.pub_yaw_rate.publish(w)

        # Compute instantaneous errors vs ground truth pose
        ex = float(self.kf.x[0, 0] - gx)
        ey = float(self.kf.x[1, 0] - gy)
        e_yaw = wrap(float(self.kf.x[6, 0] - gyaw))

        # Publish instantaneous error vector [ex, ey, e_yaw]
        err_msg = Float64MultiArray()
        err_msg.data = [ex, ey, e_yaw]
        self.pub_errors.publish(err_msg)

        # Update and publish running RMSE if requested
        if also_rmse:
            self.err_sum_sq += np.array([ex*ex, ey*ey, e_yaw*e_yaw])  # Accumulate squared errors
            self.err_count += 1                                       # Increment sample count
            rmse = np.sqrt(self.err_sum_sq / max(self.err_count, 1))  # Compute RMSE safely
            rmse_msg = Float64MultiArray()
            rmse_msg.data = rmse.tolist()
            self.pub_rmse.publish(rmse_msg)

# -------- Main entry point
def main():
    rclpy.init()            # Initialize ROS 2
    node = LocalizationKF() # Create node instance
    try:
        rclpy.spin(node)    # Keep the node alive (process callbacks)
    except KeyboardInterrupt:
        pass                
    node.destroy_node()     # Clean up node resources
    rclpy.shutdown()        # Shut down ROS 2

# Run main() 
if __name__ == "__main__":
    main()
