import Robot
import time

robot = Robot.RPC('192.168.58.2')

# Same startup sequence as in your ATX_V2.py
robot.ResetAllError()
time.sleep(0.5)
robot.RobotEnable(1)
robot.WaitMs(500)
robot.Mode(1)
# robot.WaitMs(200)

# VACUUM_TIME_S = 10      # how long the vacuum stays on
# POLL_PERIOD_S = 0.5     # how often DI0 is read and printed


# def part_present_raw():
#     """Read tool DI0 and return the raw value (0 or 1), or None on error."""
#     err, state = robot.GetToolDI(1, 1)   # id 0 = End-DI0
#     if err != 0:
#         print(f"GetToolDI error: {err}")
#         return None
#     return state


# try:
#     robot.SetToolDO(0, 1)                # vacuum ON
#     t_start = time.time()

#     while time.time() - t_start < VACUUM_TIME_S:
#         state = part_present_raw()
#         print(f"[{time.time() - t_start:5.1f}s] Part present (DI0): {state}")
#         time.sleep(POLL_PERIOD_S)

# finally:
#     robot.SetToolDO(0, 0)                # vacuum OFF (also on Ctrl+C / error)
#     print("Vacuum OFF")
#     robot.CloseRPC()


# Code bellow just to turn vacuum ON/OFF, no READ on the part_present as above code
print("Turning pump ON!")
robot.SetToolDO(0, 1)
time.sleep(10)
robot.SetToolDO(0, 0)