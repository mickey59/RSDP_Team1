from pymycobot.mycobot280 import MyCobot280
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from rclpy.timer import Timer
from rclpy.executors import ExternalShutdownException

# the camera and arm can communicate via topics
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
        starting_coords = arm.get_coords() # to get original cartesian coordinates 
        starting_angles = arm.get_angles() # to restore the original joint configuration 


        try:
            # arm.release_all_servos()
            # time.sleep(15)
            # arm.set_color(255,0,0) #Red light on
            # arm.focus_all_servos()
            # arm.set_color(255,0,0) #Red light on

    

            arm.set_color(255,0,0)
            # the coordinates are relative to the robots own coordinate system (its base frame)
            # x in mm, y in mm, z in mm, rx (roll) in degrees, ry (pitch) in degrees, rz (yaw) in degrees
            #6 values coords: (list) [x, y, z, rx, ry, rz].
            # solve_inv_kinematics returns joint angles for each joint in the robot   
            target_angles = arm.solve_inv_kinematics([20, 30, 0, 50, 50, 50], starting_angles)
            # 20mm in x direction, 30mm in y directioarm.send_angles(target_angles, 10n, 0 in the z direction, the final 3 values set the grippers orientation
            # The robot measures the gripper's position relative to this base coordinate system.
            arm.send_coords([57,-107.4,316.3,-93,12,-163],80,1) # this does inverse kinematics under the hood

            time.sleep(5)

            arm.set_color(0,255,0)

            current_coords = arm.get_coords()

            # RESET THE ARM
            arm.send_angles([0,0,0,0,0,0], 10,1)

            arm.set_color(0,255,0)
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