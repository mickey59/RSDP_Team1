from pymycobot.mycobot280 import MyCobot280
import time
#The above needs to be written at the beginning of the code, which means importing the project package

# MyCobot280 class initialization requires two parameters: serial port and baud rate

# Initialize a MyCobot280 object
# The following is the object code for the Windows version
mc = MyCobot280("/dev/ttyAMA0", 1000000)

# Read starting coords 
coords = mc.get_coords()
print("Starting:", coords)

# Increase X by 10mm, keeping everything else unchanged
target = coords.copy()
target[0] += 20

result = mc.send_coords(target, 20, 0)
print("Moving in the x axis by 20mm, result:", result)

time.sleep(5)
print("New coords:", mc.get_coords())
print("Error information:", mc.get_error_information())

# 0: No error message.
# 1 ~ 6: The corresponding joint exceeds the limit position.
# 16 ~ 19: Collision protection.
# 32: Kinematics inverse solution has no solution.
# 33 ~ 34: Linear motion has no adjacent solution.

# x 	-281.45 ~ 281.45
# y 	-281.45 ~ 281.45
# z 	-70 ~ 412.67
# rx 	-180 ~ 180
# ry 	-180 ~ 180
# rz 	-180 ~ 180

# Increase Y by 10mm, keeping everything else unchanged
target = coords.copy()
target[1] += 20

result = mc.send_coords(target, 20, 0)
print("Moving in the Y axis by 20mm, result:", result)
print("Error information:", mc.get_error_information())

time.sleep(5)
print("New coords:", mc.get_coords())


# 








