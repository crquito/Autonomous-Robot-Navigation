
from controller import Robot
import math

# ==========================================
# CS 416 FINAL PROJECT
# AUTONOMOUS NAVIGATION - VERSION 3
# ADAPTIVE OBSTACLE AVOIDANCE
# ==========================================

TIME_STEP = 64
MAX_SPEED = 6.28

# Destination Point B
GOAL_X = -0.25
GOAL_Y = -0.25

GOAL_TOLERANCE = 0.08

# Sensor settings
OBSTACLE_THRESHOLD = 80.0
CLOSE_OBSTACLE_THRESHOLD = 200.0

# Movement settings
BASE_SPEED = 0.30 * MAX_SPEED
BACKUP_STEPS = 5

# Adaptive turning settings
CLEAR_STEPS_REQUIRED = 5
ALIGN_TOLERANCE = 12.0
ALIGN_SPEED = 0.25 * MAX_SPEED

# ==========================================
# CREATE ROBOT
# ==========================================

robot = Robot()

# ==========================================
# GPS
# ==========================================

gps = robot.getDevice("gps")
gps.enable(TIME_STEP)

# ==========================================
# COMPASS
# ==========================================

compass = robot.getDevice("compass")
compass.enable(TIME_STEP)

# ==========================================
# DISTANCE SENSORS
# ==========================================

psNames = [
    'ps0', 'ps1', 'ps2', 'ps3',
    'ps4', 'ps5', 'ps6', 'ps7'
]

ps = []

for name in psNames:
    sensor = robot.getDevice(name)
    sensor.enable(TIME_STEP)
    ps.append(sensor)

# ==========================================
# MOTORS
# ==========================================

leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')

leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

leftMotor.setVelocity(0.0)
rightMotor.setVelocity(0.0)

# ==========================================
# NAVIGATION STATES
# ==========================================

NAVIGATE = 0
BACKUP = 1
TURN = 2
ALIGN = 3

state = NAVIGATE

state_counter = 0
clear_counter = 0

# -1 = left
#  1 = right

turn_direction = -1

# ==========================================
# HELPER FUNCTIONS
# ==========================================

def limit_speed(speed):

    return max(
        -MAX_SPEED,
        min(MAX_SPEED, speed)
    )


def stop_robot():

    leftMotor.setVelocity(0.0)
    rightMotor.setVelocity(0.0)


def get_heading_error(target, current):

    error = target - current

    return (error + 180) % 360 - 180


# ==========================================
# START NAVIGATION
# ==========================================

print("================================")
print("CS 416 AUTONOMOUS NAVIGATION")
print("VERSION 3")
print("================================")

print("Starting Point B navigation...")
print("Destination X:", GOAL_X)
print("Destination Y:", GOAL_Y)

print("Adaptive obstacle avoidance enabled.")

step_counter = 0

# ==========================================
# MAIN LOOP
# ==========================================

while robot.step(TIME_STEP) != -1:

    # ======================================
    # GPS POSITION
    # ======================================

    position = gps.getValues()

    x = position[0]
    y = position[1]

    dx = GOAL_X - x
    dy = GOAL_Y - y

    distance = math.sqrt(dx * dx + dy * dy)

    # ======================================
    # CHECK DESTINATION
    # ======================================

    if distance < GOAL_TOLERANCE:

        stop_robot()

        print("")
        print("================================")
        print("DESTINATION REACHED!")
        print("================================")

        print("Final Robot Position:")
        print("X:", round(x, 4))
        print("Y:", round(y, 4))

        print("Destination Position:")
        print("X:", GOAL_X)
        print("Y:", GOAL_Y)

        print("Remaining Distance:",
              round(distance, 4))

        print("================================")

        break

    # ======================================
    # COMPASS DIRECTION
    # ======================================

    north = compass.getValues()

    heading = math.degrees(
        math.atan2(north[1], north[0])
    )

    target_heading = math.degrees(
        math.atan2(dx, dy)
    )

    heading_error = get_heading_error(
        target_heading,
        heading
    )

    # ======================================
    # DISTANCE SENSOR READINGS
    # ======================================

    psValues = [
        sensor.getValue() for sensor in ps
    ]

    # Preserve the original side groups.

    right_values = psValues[0:3]
    left_values = psValues[5:8]

    right_sum = sum(right_values)
    left_sum = sum(left_values)

    # Front-facing sensor group

    front_values = [
        psValues[0],
        psValues[1],
        psValues[2],
        psValues[5],
        psValues[6],
        psValues[7]
    ]

    front_max = max(front_values)

    front_obstacle = (
        front_max > OBSTACLE_THRESHOLD
    )

    close_obstacle = (
        front_max > CLOSE_OBSTACLE_THRESHOLD
    )

    # ======================================
    # STATE 1: NORMAL NAVIGATION
    # ======================================

    if state == NAVIGATE:

        if front_obstacle:

            print("")
            print("Obstacle detected!")
            print("Starting adaptive avoidance...")

            # Choose the side with less
            # detected obstacle activity.

            if right_sum > left_sum:

                turn_direction = -1

                print("Selected left turn")

            elif left_sum > right_sum:

                turn_direction = 1

                print("Selected right turn")

            else:

                turn_direction *= -1

                print("Alternating turn direction")

            clear_counter = 0
            state_counter = 0

            if close_obstacle:

                state = BACKUP

                print("Obstacle is close.")
                print("Backing up...")

            else:

                state = TURN

                print("Beginning adaptive turn.")

    # ======================================
    # STATE 2: BACKUP
    # ======================================

    if state == BACKUP:

        leftSpeed = -0.25 * MAX_SPEED
        rightSpeed = -0.25 * MAX_SPEED

        state_counter += 1

        if state_counter >= BACKUP_STEPS:

            state = TURN
            state_counter = 0
            clear_counter = 0

            print("Backup completed.")
            print("Checking obstacle clearance...")

    # ======================================
    # STATE 3: ADAPTIVE TURN
    # ======================================

    elif state == TURN:

        # Continue turning in the selected
        # direction while checking sensors.

        if turn_direction == -1:

            leftSpeed = 0.15 * MAX_SPEED
            rightSpeed = 0.40 * MAX_SPEED

        else:

            leftSpeed = 0.40 * MAX_SPEED
            rightSpeed = 0.15 * MAX_SPEED

        # Require several consecutive clear
        # readings before leaving this state.

        if not front_obstacle:

            clear_counter += 1

        else:

            clear_counter = 0

        if clear_counter >= CLEAR_STEPS_REQUIRED:

            state = ALIGN

            clear_counter = 0
            state_counter = 0

            print("Obstacle cleared!")
            print("Beginning direction recovery...")

    # ======================================
    # STATE 4: ALIGN WITH DESTINATION
    # ======================================

    elif state == ALIGN:

        # Check again in case another obstacle
        # appears while realigning.

        if front_obstacle:

            state = TURN
            clear_counter = 0

            print("Obstacle detected during recovery.")
            print("Returning to avoidance mode.")

        elif abs(heading_error) > ALIGN_TOLERANCE:

            # Rotate toward Point B.

            correction = max(
                -ALIGN_SPEED,
                min(
                    ALIGN_SPEED,
                    heading_error * 0.015
                )
            )

            leftSpeed = correction
            rightSpeed = -correction

        else:

            # Direction is sufficiently aligned.

            state = NAVIGATE
            state_counter = 0

            print("Direction recovery completed.")
            print("Resuming Point B navigation.")

            leftSpeed = BASE_SPEED
            rightSpeed = BASE_SPEED

    # ======================================
    # NORMAL NAVIGATION MOVEMENT
    # ======================================

    elif state == NAVIGATE:

        turn = heading_error * 0.025

        turn = max(
            -0.35 * MAX_SPEED,
            min(0.35 * MAX_SPEED, turn)
        )

        leftSpeed = BASE_SPEED + turn
        rightSpeed = BASE_SPEED - turn

    # ======================================
    # LIMIT MOTOR SPEEDS
    # ======================================

    leftSpeed = limit_speed(leftSpeed)
    rightSpeed = limit_speed(rightSpeed)

    # ======================================
    # APPLY MOTOR SPEEDS
    # ======================================

    leftMotor.setVelocity(leftSpeed)
    rightMotor.setVelocity(rightSpeed)

    # ======================================
    # NAVIGATION INFORMATION
    # ======================================

    step_counter += 1

    if step_counter % 10 == 0:

        print("--------------------------------")

        print("Robot Position:")
        print("X:", round(x, 3))
        print("Y:", round(y, 3))

        print("Distance to Goal:",
              round(distance, 3))

        print("Robot Heading:",
              round(heading, 2))

        print("Target Heading:",
              round(target_heading, 2))

        print("Heading Error:",
              round(heading_error, 2))

        if state == BACKUP:

            print("Navigation: Backing up")

        elif state == TURN:

            print("Navigation: Avoiding obstacle")

        elif state == ALIGN:

            print("Navigation: Recovering direction")

        else:

            print("Navigation: Moving toward Point B")
