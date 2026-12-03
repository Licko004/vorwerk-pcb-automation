import Robot

robot = Robot.RPC('192.168.58.2')
print("Connected to the robot controller.")

robot.LoadDefaultProgConfig(1, "/fruser/autostart.lua")