import Robot
import time

# Establish a connection with the robot controller and return a robot object if the connection is successful
robot = Robot.RPC('192.168.58.2')

robot.ResetAllError()
time.sleep(0.5)
robot.RobotEnable(1) #Enabled


## Tool = 3 --> InfeedVacuum

### Definition of parameters to move the robot (user = 1, tool = 1 -> toolcoord1 and gripperV1 tool): ###
tool = 3 # Used and tool and TCP
user = 0# Used coordinate system
acc = 20 # Acceleration
vel = 20 # Speed
ovl = 100.0
oacc = 100.0
blendT = 200.0
blendR = 0.0
flag = 0
search = 0
blendMode = 0
velAccMode = 0
offset_pos = [0.0] * 6
epos = [0.0] * 4

Lift_err = robot.MoveJ(joint_pos = InfeedVacTest, tool=tool, user=user, vel=vel, acc=acc, ovl=ovl, exaxis_pos=epos, blendT=blendT, offset_flag=flag, offset_pos=offset_pos)