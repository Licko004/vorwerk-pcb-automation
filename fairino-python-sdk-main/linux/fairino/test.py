import Robot
import time

# This script connects to the robot, enables it, and turns on Tool Digital Output #0.
# It will hold the output ON for 10 seconds, then turn it off and disconnect safely.

robot = None  # Define robot object outside the try block for the finally clause

# try:
    # 1. Establish a connection with the robot controller
print("Connecting to robot at 192.168.58.2...")
robot = Robot.RPC('192.168.58.2')
print("Connection successful.")

    # 2. Initialize the robot
robot.ResetAllError()
time.sleep(0.5)
robot.Mode(0)  # Set to manual mode
time.sleep(0.5)
robot.RobotEnable(0) # Enable the robot
#     print("Robot initialized and enabled.")
#     time.sleep(1)

#     # 3. Turn the Tool Digital Output ON
#     # robot.SetToolDO(index, value)
#     #   index: The pin number on the tool flange (0 is the first one)
#     #   value: 1 for ON, 0 for OFF
#     print("\n>>> Turning Tool DO #0 ON <<<")
#     print("You should now measure 24V at the relay output.")
#     robot.SetToolDO(0, 1)

#     # 4. Hold the output ON for 10 seconds
#     print("Keeping the output ON for 5 seconds...")
#     time.sleep(5)

# except Exception as e:
#     print(f"\nAn error occurred: {e}")

# finally:
#     # 5. Safely shut down
#     # This block will run even if the script is interrupted (e.g., with Ctrl+C)
#     if robot:
#         print("\n>>> Turning Tool DO #0 OFF <<<")
#         robot.SetToolDO(0, 0) # IMPORTANT: Always turn the output off
#         time.sleep(0.5)

#         robot.Mode(1)
#         robot.CloseRPC()
#         print("Script finished.")
