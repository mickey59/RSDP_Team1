from pymycobot.mycobot280 import MyCobot280
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from rclpy.timer import Timer
from rclpy.executors import ExternalShutdownException


# the camera also outputs the colour of the block
# the camera also outputs the height and width and length of the block
# the 3rd parameter it outputs its 3d position 
# the camera outputs the final parameter is the distance to the block from the camera

# the camera also does the same for obstacles and bins
class RobotArm(Node):
    def __init__(self):
        super().__init__('adaptive_gripper')

        arm = MyCobot280("/dev/ttyAMA0", 1000000)

        arm.set_gripper_state(1, 40, 1)

        # Get current joint angles
        current_angles = arm.get_angles()


        try:
            # arm.release_all_servos()
            # time.sleep(15)
            # arm.set_color(255,0,0) #Red light on
            # arm.focus_all_servos()
            # arm.set_color(255,0,0) #Red light on

            #target_coords = arm.solve_inv_kinematics([0, 0, 0, 0, 0, 0], current_angles)
            
            #6 values
            target_coords = arm.solve_inv_kinematics([20, 30, 0, 50, 50, 50], current_angles)
            arm.send_coords(target_coords, 10, 0)
        except: 
            self.get_logger().info(arm.get_error_information())


def main(args: list[str] | None = None) -> None:
    """
    The main function.
    :param args: Not used directly by the user, but used by ROS2 to configure certain aspects of the Node.
    """
    try:
        rclpy.init(args=args)

        node = RobotArm()

        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:
        print(e)

if __name__ == '__main__':
    main()