#import ROS2 librarires and message type
import rclpy
from rclpy.node import Node
from mocap4r2_msgs.msg import RigidBodies # Custom message contains motion capture data
from nav_msgs.msg import Odometry # Standard message for publishing odometry
from geometry_msgs.msg import Pose, Twist # Messages for position (Pose) and velocity (Twist)
from std_msgs.msg import Header # Standard header message
 
 # Create a class for the localization node
class LocalizationNode(Node):
    def __init__(self):
        super().__init__('localization_node') # Initialize the node with the name 'localization_node'
 
        # Subscribe to /pose_modelcars topic
        self.subscription = self.create_subscription(
            RigidBodies, # message type
            '/pose_modelcars', # topic
            self.pose_callback, # callback function
            10 # queue size
        )
 
        # Create publisher to /odom topic
        self.publisher = self.create_publisher(Odometry, '/odom', 10)
 
    # Callback function runs every time a new message is received on /pose_modelcars
    def pose_callback(self, msg):
        odom_msg = Odometry() # Create a new Odometry message
 
        # Fill header
        odom_msg.header = Header()
        odom_msg.header.stamp = self.get_clock().now().to_msg() # Current time
        odom_msg.header.frame_id = 'odom' # Frame ID for odometry
 
        # If the message contains any rigid bodies
        if len(msg.rigidbodies) > 0:
            # Get the pose of the 5th rigid body (index 4)
            body = msg.rigidbodies[4] 
            odom_msg.pose.pose = body.pose # Assign the pose to the odometry message
 
        self.publisher.publish(odom_msg) # Publish the odometry message to /odom
 
# Main function
def main(args=None):
    rclpy.init(args=args) # Initialize ROS2
    node = LocalizationNode() # Create the localization node
    rclpy.spin(node) # Keep the node running
    node.destroy_node() # Destroy the node when done
    rclpy.shutdown() # Shutdown ROS2
    
if __name__ == '__main__':
    localization_node()
    
 
