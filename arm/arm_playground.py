from pymycobot.mycobot280 import MyCobot280
import time
#The above needs to be written at the beginning of the code, which means importing the project package

# MyCobot280 class initialization requires two parameters: serial port and baud rate

# Initialize a MyCobot280 object
# The following is the object code for the Windows version
mc = MyCobot280("/dev/ttyAMA0", 1000000)

i = 2
# Loop 2 times
while i > 0:
    mc.set_color(0,0,255) #Blue light on get it to indicate different phases 
    time.sleep(2) #Wait 2 seconds
    mc.set_color(255,0,0) #Red light on
    time.sleep(2) #Wait 2 seconds
    mc.set_color(0,255,0) #Green light on
    time.sleep(2) #Wait 2 seconds
    i -= 1

# Lights can be helpful to indicate different phases and for feedback with the robot 

# Gets the current angle of all joints
angles = mc.get_angles()
print(angles)

# Set 1 joint to move to 40 and speed to 20
mc.send_angle(1, 40, 20)