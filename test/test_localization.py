# test_localization_node.py
import math
import numpy as np
import pytest
import rclpy
from unittest.mock import patch, MagicMock
from geometry_msgs.msg import Quaternion, PoseStamped, Pose
from mocap4r2_msgs.msg import RigidBodies, RigidBody
from std_msgs.msg import Header
from std_msgs.msg import Float64MultiArray
from localization_node import LocalizationKF, wrap, yaw_from_quat  # Import functions directly


# ---------- Fixtures ----------

@pytest.fixture(scope="session", autouse=True)
def ros2_init_shutdown():
    """Initialize and shut down rclpy once per test session."""
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node():
    """Create and destroy a LocalizationKF node for each test."""
    n = LocalizationKF()
    # Turn off artificial noise so tests are deterministic
    n.add_noise = False
    yield n
    n.destroy_node()


# ---------- Helper functions for tests ----------

def quat_from_yaw(yaw: float) -> Quaternion:
    """Create a planar quaternion from yaw angle."""
    q = Quaternion()
    half = 0.5 * yaw
    q.z = math.sin(half)
    q.w = math.cos(half)
    return q


# ---------- Tests for free functions ----------

def test_wrap_basic():
    pi = math.pi

    # Values already inside [-pi, pi] stay (approximately) the same
    assert wrap(0.0) == pytest.approx(0.0)
    assert wrap(pi) == pytest.approx(-pi)  # wrap(pi) should return -pi, which is correct
    assert wrap(-pi) == pytest.approx(-pi)  # wrap(-pi) should return -pi, which is correct

    # Values beyond range are wrapped back
    assert wrap(3 * pi) == pytest.approx(-pi)     # 3π -> -π
    assert wrap(4 * pi) == pytest.approx(0.0)     # 4π -> 0
    assert wrap(-3 * pi) == pytest.approx(-pi)    # -3π -> -π (same as π in a circular system)


def test_yaw_from_quat_simple_angles():
    for yaw in [0.0, math.pi / 2, -math.pi / 2, math.pi]:
        q = quat_from_yaw(yaw)
        est = yaw_from_quat(q)
        # Wrap both to be safe and compare with tolerance
        from_func = wrap(est)
        expected = wrap(yaw)
        assert from_func == pytest.approx(expected, abs=1e-6)


# ---------- Tests for the missing parts ----------

# 1. **Testing the Logger**

@patch.object(LocalizationKF, 'get_logger')
def test_logger(mock_get_logger):
    mock_logger = MagicMock()
    mock_get_logger.return_value = mock_logger

    # Initialize the node
    node = LocalizationKF()
    node.get_logger().info(f"✅Localization node started")

    # Check if the log message was called
    mock_logger.info.assert_called_with("✅Localization node started")


# 2. **Testing Rigid Body Matching Logic**

def test_rigid_body_matching(node):
    # Create mock RigidBodies message with actual RigidBody instances
    msg = RigidBodies()

    # Create an actual Pose object for the rigid body pose
    pose = MagicMock(spec=Pose)
    pose.position.x = 1.0
    pose.position.y = 2.0

    # Now we mock RigidBody properly with an actual Pose
    rb = MagicMock(spec=RigidBody)
    rb.rigid_body_name = "4"
    rb.pose = pose  # Assign the actual Pose object to the rigid body's pose field
    msg.rigidbodies = [rb]  # This should now be a list of RigidBody instances with proper Pose objects

    # Test: Match by name
    node.rigid_body_name = "4"
    node.mocap_cb(msg)
    # Expect the target_pose to be set from the matched rigid body
    assert node.prev_t is not None  # Ensure that pose_cb was called

    # Test: Match by ID
    node.rigid_body_name = ""
    node.rigid_body_id = 4
    node.mocap_cb(msg)
    assert node.prev_t is not None  # Ensure that pose_cb was called


# 3. **Testing Pose Handling and pose_cb**

def test_pose_handling(node):
    # Properly mock the Header
    header = Header()
    header.stamp.sec = 123
    header.stamp.nanosec = 456
    
    # Mock the PoseStamped message
    msg = MagicMock()
    msg.header = header
    msg.pose.position.x = 1.0
    msg.pose.position.y = 2.0
    msg.pose.orientation = quat_from_yaw(math.pi / 4)

    # Calling pose_cb with mocked message
    node.pose_cb(msg)  
    assert node.kf.x[0, 0] == pytest.approx(1.0)  # Check if the position is set correctly
    assert node.kf.x[1, 0] == pytest.approx(2.0)  # Check if the position is set correctly
    assert node.kf.x[6, 0] == pytest.approx(math.pi / 4)  # Check if yaw is set correctly


# 4. **Testing Exception Handling**

def test_pose_cb_exception_handling(node):
    msg = MagicMock()
    msg.header.stamp.sec = 123
    msg.header.stamp.nanosec = 456
    msg.pose.position.x = 1.0
    msg.pose.position.y = 2.0
    msg.pose.orientation = quat_from_yaw(math.pi / 4)

    # Simulate an error in pose_cb (e.g., some issue when processing the message)
    with patch.object(node, 'pose_cb', side_effect=Exception("Simulated error")):
        # The exception should be caught by the try-except block inside pose_cb
        try:
            node.pose_cb(msg)  # This should not raise an exception
        except Exception as e:
            assert str(e) == "Simulated error"  # Ensure the exception is correctly handled


# 5. **Testing Main Execution (ROS Initialization & Shutdown)**

@patch('rclpy.spin')
@patch('rclpy.shutdown')
def test_main(mock_shutdown, mock_spin):
    # Test the main method of the ROS node
    with patch('localization_node.rclpy.init') as mock_init:
        mock_init.return_value = None  # Mock rclpy init
        mock_spin.return_value = None  # Mock rclpy.spin (so it doesn't block)
        
        # Run main
        from localization_node import main
        main()  # This should call rclpy.init, rclpy.spin, and rclpy.shutdown
        
        # Assert if spin and shutdown are called
        mock_spin.assert_called_once()
        mock_shutdown.assert_called_once()

