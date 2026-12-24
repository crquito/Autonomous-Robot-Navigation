from controller import Robot, Motor

TIME_STEP = 64

MAX_SPEED = 6.28

# Create the Robot instance
robot = Robot()

# Get the motor devices
# Set target position to infinity for speed control
leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')

leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

# Set motor speeds to 10% of the maximum speed
leftMotor.setVelocity(0.1 * MAX_SPEED)
rightMotor.setVelocity(0.1 * MAX_SPEED)

# Keep the simulation running
while robot.step(TIME_STEP) != -1:
    pass
b