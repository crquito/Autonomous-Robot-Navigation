from controller import Robot

# E-PUCK OBSTACLE AVOIDANCE
# CS 416 - WEBOTS

TIME_STEP = 64
MAX_SPEED = 6.28

# Obstacle detection threshold
OBSTACLE_THRESHOLD = 80.0

# CREATE ROBOT

robot = Robot()

# INITIALIZE DISTANCE SENSORS

psNames = [
    'ps0', 'ps1', 'ps2', 'ps3',
    'ps4', 'ps5', 'ps6', 'ps7'
]

ps = []

for name in psNames:
    sensor = robot.getDevice(name)
    sensor.enable(TIME_STEP)
    ps.append(sensor)

# INITIALIZE MOTORS

leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')

leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)

# START CONTROLLER

print("================================")
print("E-PUCK OBSTACLE AVOIDANCE")
print("================================")

print("Robot is ready.")
print("Obstacle detection enabled.")

# MAIN CONTROL LOOP

while robot.step(TIME_STEP) != -1:

    # Read all distance sensors

    sensorValues = [
        sensor.getValue() for sensor in ps
    ]

    # Detect obstacles on the right

    right_obstacle = (
        sensorValues[0] > OBSTACLE_THRESHOLD or
        sensorValues[1] > OBSTACLE_THRESHOLD or
        sensorValues[2] > OBSTACLE_THRESHOLD
    )

    # Detect obstacles on the left

    left_obstacle = (
        sensorValues[5] > OBSTACLE_THRESHOLD or
        sensorValues[6] > OBSTACLE_THRESHOLD or
        sensorValues[7] > OBSTACLE_THRESHOLD
    )

    # OBSTACLE AVOIDANCE

    if left_obstacle and right_obstacle:

        # Obstacle detected on both sides
        print("Obstacles detected on both sides!")

        leftSpeed = -0.4 * MAX_SPEED
        rightSpeed = -0.4 * MAX_SPEED

    elif left_obstacle:

        # Obstacle detected on the left
        print("Obstacle detected on the left!")

        leftSpeed = 0.4 * MAX_SPEED
        rightSpeed = -0.4 * MAX_SPEED

    elif right_obstacle:

        # Obstacle detected on the right
        print("Obstacle detected on the right!")

        leftSpeed = -0.4 * MAX_SPEED
        rightSpeed = 0.4 * MAX_SPEED

    else:

        # No obstacle detected
        print("Path clear - moving forward")

        leftSpeed = 0.5 * MAX_SPEED
        rightSpeed = 0.5 * MAX_SPEED

    # LIMIT MOTOR SPEEDS

    leftSpeed = max(
        -MAX_SPEED,
        min(MAX_SPEED, leftSpeed)
    )

    rightSpeed = max(
        -MAX_SPEED,
        min(MAX_SPEED, rightSpeed)
    )

    # APPLY MOTOR SPEEDS

    leftMotor.setVelocity(leftSpeed)
    rightMotor.setVelocity(rightSpeed)

