# Autonomous Robot Navigation Using Webots

## Project Overview

This project implements an autonomous e-puck robot navigation system using Python and the Webots robotics simulator. The robot navigates through a simulated environment toward a predefined destination, Point B, while detecting and avoiding obstacles.

## Technologies Used

- Python
- Webots Robotics Simulator
- GPS Sensor
- Compass Sensor
- Proximity Sensors
- E-puck Robot

## Key Features

- **Autonomous Navigation:** Moves the robot toward a predefined destination.
- **GPS Positioning:** Tracks the robot's position in the simulation.
- **Compass Navigation:** Determines the robot's heading.
- **Obstacle Detection:** Uses proximity sensors to identify nearby obstacles.
- **Adaptive Obstacle Avoidance:** Adjusts the robot's movement when obstacles are detected.
- **Destination Detection:** Recognizes when the robot reaches Point B.

## Destination Coordinates

- X: -0.25
- Y: -0.25
- Goal tolerance: 0.08 meters

## Project Structure

```text
Autonomous-Robot-Navigation/
├── controllers/
│   ├── autonomous_navigation/
│   │   └── autonomous_navigation.py
│   ├── epuck_avoid_collision/
│   └── epuck_go_forward/
├── worlds/
│   ├── navigation_world.wbt
│   ├── collision_avoidance.wbt
│   ├── obstacles.wbt
│   └── my_first_simulation.wbt
├── plugins/
├── libraries/
├── protos/
├── projectpaper.pdf
├── README.md
└── CS416-FinalProject.zip
```

## How It Works

1. The robot obtains its position using GPS.
2. It uses the compass to determine its heading.
3. It calculates the direction and distance to Point B.
4. Proximity sensors detect nearby obstacles.
5. The adaptive obstacle avoidance system adjusts the robot's movement.
6. The robot resumes navigation toward its destination.
7. The controller identifies when Point B has been reached.

## What I Learned

This project provided hands-on experience with autonomous robotics, sensor integration, robot localization, navigation algorithms, obstacle avoidance, Python programming, and simulation testing using Webots.

## Author

Carlos Quito

Computer Science Graduate Student
