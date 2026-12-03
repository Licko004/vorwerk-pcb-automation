
import Robot
import time
# Establish a connection with the robot controller and return a robot object if the connection is successful

robot = Robot.RPC('192.168.58.2')

robot.ResetAllError()

time.sleep(0.5)
robot.RobotEnable(1)


# TR1_TOP = [-6, 4, 0, 0, 0, 0] # Relative to woobjcoord1 (USER 1)
# TR1_TOP_joints = [-149.259, -92.776, -120.027, -57.197, 90, 31.490] #50mm nad prvim modulom, top tray

# TR1_TOP_pick = [-6, 4, -26, 0, 0, 0]

# TR1_OUT_Z = TR1_TOP[2]-100
# TR1_TOP_out = [TR1_TOP[0], TR1_TOP[1], TR1_OUT_Z] + TR1_TOP[3:6]

# print(TR1_TOP_out)

# InvErr1, TR1_TOP_out_joints = robot.GetInverseKin(0, TR1_TOP_out, config=-1)
# print(TR1_TOP_out_joints)
# robot.SetToolDO(0,1)
# time.sleep(10)

# robot.SetToolDO(0,0)

# DIreadErr, DI_state = robot.GetToolDI(0,0)
# print(f"DI state is: {DI_state}")

# if DI_state == 0:
#     robot.SetToolDO(0,1)
#     print("Motor ON!")
# else:
#     robot.SetToolDO(0,0)
#     print("Motor OFF!")


####### DI read ##########

# def read_DI_state(DI_pin):
#     DIreadErr, DI_state = robot.GetDI(0, DI_pin)
#     return DI_state

# while True:
#     state = read_DI_state(7)
#     print(f"DI0 state is: {state}")

# time.sleep(1)

# robot.SetToolDO(0,1)
# time.sleep(4)
# state_new = read_DI_state(0)
# print(f"DI0 state when gripped: {state_new}")

# time.sleep(1)
# robot.SetToolDO(0,0)

# robot.RobotEnable(0)

# Enable a DO:
time.sleep(2)
print("Turning pump ON!")
robot.SetToolDO(0, 1)
time.sleep(0.5)
robot.SetToolDO(0, 0)

# time.sleep(3)
# print("Turning pump OFF!")
# robot.SetToolDO(0, 1)
# time.sleep(0.5)
# robot.SetToolDO(0, 0)

# time.sleep(1)
# print("Turning magnet off!")
# robot.SetToolDO(1, 1)
# time.sleep(5)
# robot.SetToolDO(1, 0)

# robot.RobotEnable(1)

# while(1):
#     state = robot.GetToolDI(0)
#     print(state)
    
robot.Mode(1)
# while True: 
#     state = robot.GetDI(7)
#     print(f"DI7 state: {state}")

    
