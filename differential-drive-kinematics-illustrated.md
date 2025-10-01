# Differential Drive Mobile Robot Kinematics: Forward and Inverse

## Table of Contents
1. [Introduction](#introduction)
2. [Robot Configuration and Coordinate Systems](#robot-configuration-and-coordinate-systems)
3. [Kinematic Constraints](#kinematic-constraints)
4. [Forward Kinematics](#forward-kinematics)
5. [Inverse Kinematics](#inverse-kinematics)
6. [Instantaneous Center of Curvature (ICC)](#instantaneous-center-of-curvature-icc)
7. [Odometry and Practical Implementation](#odometry-and-practical-implementation)
8. [Special Motion Cases](#special-motion-cases)
9. [Physical Meaning and Applications](#physical-meaning-and-applications)
10. [Conclusion](#conclusion)

## Introduction

Differential drive is one of the most common locomotion mechanisms for mobile robots. It consists of two independently driven wheels mounted on a common axle, with additional passive wheels (such as casters) for stability. This configuration allows the robot to move forward, backward, turn, and rotate in place by controlling the velocities of the two drive wheels independently.

![ICC for Differential Drive Robot](image:25)

The kinematics of differential drive robots involves understanding how individual wheel velocities relate to the overall motion of the robot in terms of linear and angular velocities. This relationship is fundamental for robot control, path planning, and localization.

## Robot Configuration and Coordinate Systems

### Physical Setup

A differential drive robot typically consists of:
- Two drive wheels with radius `r` separated by distance `l` (wheelbase)
- One or more passive support wheels (casters)
- A robot body/chassis

![Differential Drive Robot Schematic and Mathematical Model](diff_robot_kinematics.jpg)

### Coordinate Systems

Two coordinate systems are essential for describing differential drive kinematics:

1. **Global (World) Frame**: Fixed coordinate system `{W}` with origin at a reference point
   - Position: `(x, y)`
   - Orientation: `θ` (heading angle)

2. **Robot (Body) Frame**: Coordinate system `{R}` attached to the robot
   - Origin typically at the midpoint between the drive wheels
   - x-axis pointing forward, y-axis pointing left

![Differential Drive Robot Coordinate System](image:30)

### Robot Pose

The robot's configuration (pose) is described by:
```
q = [x, y, θ]ᵀ
```

Where:
- `x, y`: Position of the robot's reference point in the global frame
- `θ`: Orientation angle (heading) measured counterclockwise from the global x-axis

## Kinematic Constraints

### Non-holonomic Constraints

Differential drive robots are subject to **non-holonomic constraints**, meaning they cannot move instantaneously in all directions. The primary constraint is:

**No-slip condition**: The robot cannot move sideways (lateral motion is constrained).

This constraint can be expressed mathematically as:
```
ẋ sin(θ) - ẏ cos(θ) = 0
```

This equation states that the velocity of the robot's reference point must be tangent to the path (no lateral component).

### Velocity Constraints

The robot's motion is constrained such that:
- Linear velocity `v` is always in the direction of the robot's heading
- The robot can only achieve certain combinations of linear and angular velocities

## Forward Kinematics

Forward kinematics answers the question: *"Given the wheel velocities `vₗ` and `vᵣ`, what are the resulting linear and angular velocities of the robot?"*

![Differential Drive Robot Kinematics Diagram](diff_robot.png)

### Derivation

Consider a differential drive robot with:
- Left wheel velocity: `vₗ`
- Right wheel velocity: `vᵣ`
- Wheelbase (distance between wheels): `l`

#### Step 1: Instantaneous Center of Curvature (ICC)

When the robot moves with different wheel velocities, it rotates about a point called the Instantaneous Center of Curvature (ICC). Both wheels must have the same angular velocity `ω` about this point.

For the left wheel: `ω(R - l/2) = vₗ`
For the right wheel: `ω(R + l/2) = vᵣ`

Where `R` is the distance from the robot's center to the ICC.

#### Step 2: Solving for Angular Velocity and Radius

From the above equations:
```
ω = (vᵣ - vₗ)/l
```

```
R = (l/2) × (vₗ + vᵣ)/(vᵣ - vₗ)
```

#### Step 3: Linear Velocity

The linear velocity of the robot's center is:
```
v = ωR = (vₗ + vᵣ)/2
```

### Forward Kinematics Equations

The complete forward kinematics model is:

```
v = (vᵣ + vₗ)/2
ω = (vᵣ - vₗ)/l
```

In terms of the robot's pose derivatives:
```
ẋ = v cos(θ) = ((vᵣ + vₗ)/2) cos(θ)
ẏ = v sin(θ) = ((vᵣ + vₗ)/2) sin(θ)  
θ̇ = ω = (vᵣ - vₗ)/l
```

### Matrix Form

The forward kinematics can be expressed in matrix form:
```
[ẋ]   [cos(θ)/2   cos(θ)/2] [vᵣ]
[ẏ] = [sin(θ)/2   sin(θ)/2] [vₗ]
[θ̇]   [1/l        -1/l    ]
```

### Physical Meaning

- **Linear velocity `v`**: Average of the two wheel velocities, representing forward/backward motion
- **Angular velocity `ω`**: Proportional to the difference in wheel velocities, representing rotational motion
- The factor `1/l` in the angular velocity equation shows that a wider wheelbase results in less rotation for the same velocity difference

![Detailed Robot Kinematics with Coordinate System](wheels_1.png)

## Inverse Kinematics

Inverse kinematics answers the question: *"Given desired linear velocity `v` and angular velocity `ω`, what wheel velocities `vₗ` and `vᵣ` are required?"*

### Derivation

Starting from the forward kinematics equations:
```
v = (vᵣ + vₗ)/2  →  vᵣ + vₗ = 2v
ω = (vᵣ - vₗ)/l  →  vᵣ - vₗ = ωl
```

Solving this system of equations:
```
vᵣ = v + (ωl)/2
vₗ = v - (ωl)/2
```

### Matrix Form

The inverse kinematics can be expressed as:
```
[vᵣ] = [1   l/2] [v]
[vₗ]   [1  -l/2] [ω]
```

### Physical Meaning

- When `ω = 0` (straight line motion): `vᵣ = vₗ = v`
- When `v = 0` (pure rotation): `vᵣ = -vₗ = ωl/2`
- The term `ωl/2` represents the additional/reduced velocity needed for each wheel to achieve the desired rotation

## Instantaneous Center of Curvature (ICC)

![Kinematics of Differential Drive with ICC](image:33)

The ICC is a fundamental concept in differential drive kinematics. It represents the instantaneous center about which the robot rotates at any given moment.

### ICC Location

The ICC coordinates in the global frame are:
```
ICCₓ = x - R sin(θ)
ICCᵧ = y + R cos(θ)
```

Where:
```
R = (l/2) × (vₗ + vᵣ)/(vᵣ - vₗ)
```

![Differential Drive Robot with ICC and Wheel Velocities](displacement.png)

### Physical Interpretation

- The ICC lies on the line perpendicular to the robot's wheelbase
- Distance `R` from the robot's center to the ICC determines the curvature of the path
- When `R → ∞` (vᵣ = vₗ), the robot moves in a straight line
- When `R = 0` (vᵣ = -vₗ), the robot rotates in place

### Forward Kinematics Using ICC

The robot's motion can be described as rotation about the ICC:
```
[x']   [cos(ωΔt)  -sin(ωΔt)  0] [x - ICCₓ]   [ICCₓ]
[y'] = [sin(ωΔt)   cos(ωΔt)  0] [y - ICCᵧ] + [ICCᵧ]
[θ']   [0          0          1] [θ       ]   [ωΔt ]
```

This represents a rotation transformation about the ICC followed by a translation.

## Odometry and Practical Implementation

### Wheel Encoder-Based Odometry

In practice, robot motion is determined from wheel encoder measurements:

![Robot Odometry with Tracking Wheels](image:29)

Given encoder counts `nₗ` and `nᵣ` over time interval `Δt`:

```
Δsₗ = (nₗ × 2πr)/Nₑₙc    (distance traveled by left wheel)
Δsᵣ = (nᵣ × 2πr)/Nₑₙc    (distance traveled by right wheel)
```

Where:
- `r`: wheel radius
- `Nₑₙc`: encoder resolution (counts per revolution)

### Odometry Equations

The change in robot pose is calculated as:
```
Δs = (Δsᵣ + Δsₗ)/2         (average distance)
Δθ = (Δsᵣ - Δsₗ)/l         (change in orientation)

Δx = Δs cos(θ + Δθ/2)      (change in x position)
Δy = Δs sin(θ + Δθ/2)      (change in y position)
```

### Updated Pose

```
x' = x + Δx
y' = y + Δy  
θ' = θ + Δθ
```

## Special Motion Cases

![Basic Movements of Differential Drive Robot](image:31)

### Case 1: Straight Line Motion
- Condition: `vₗ = vᵣ = v`
- Result: `ω = 0`, `R → ∞`
- Motion: Robot moves straight forward/backward

### Case 2: Pure Rotation (Spinning in Place)
- Condition: `vₗ = -vᵣ`
- Result: `v = 0`, `R = 0`
- Motion: Robot rotates about its center

### Case 3: Turning About One Wheel
- Left wheel stationary (`vₗ = 0`): `R = l/2`, robot turns about left wheel
- Right wheel stationary (`vᵣ = 0`): `R = -l/2`, robot turns about right wheel

### Case 4: Circular Arc Motion
- Condition: `vₗ ≠ vᵣ`, both non-zero
- Result: Robot follows a circular arc with radius `R`

## Physical Meaning and Applications

### Control Implications

1. **Path Following**: Given a desired path, inverse kinematics determines required wheel velocities
2. **Trajectory Generation**: Forward kinematics predicts robot motion for given control inputs
3. **Obstacle Avoidance**: Understanding motion constraints helps in planning feasible paths

### Limitations and Challenges

1. **Sensitivity**: Small differences in wheel velocities cause significant changes in trajectory
2. **Slippage**: Real wheels may slip, violating the no-slip assumption
3. **Mechanical Imperfections**: Wheel radius variations, wheelbase measurement errors
4. **Calibration**: Regular calibration needed for accurate odometry

### Applications in Robotics

- **Mobile Robot Navigation**: Path planning and following
- **SLAM (Simultaneous Localization and Mapping)**: Odometry provides motion estimates
- **Warehouse Automation**: AGVs (Automated Guided Vehicles)
- **Service Robots**: Vacuum cleaners, delivery robots
- **Educational Robotics**: Simple and intuitive control mechanism

## Conclusion

Differential drive kinematics provides the fundamental mathematical framework for understanding and controlling two-wheeled mobile robots. The key insights are:

1. **Forward Kinematics**: Relates wheel velocities to robot motion through simple linear equations
2. **Inverse Kinematics**: Enables computation of required wheel velocities for desired robot motion
3. **Non-holonomic Constraints**: Limit instantaneous motion directions but don't restrict reachable positions
4. **ICC Concept**: Provides geometric interpretation of robot motion as rotation about instantaneous centers

The mathematical elegance of differential drive kinematics, combined with its practical implementability, makes it one of the most popular locomotion mechanisms in mobile robotics. Understanding these concepts is essential for anyone working with mobile robots, from basic control to advanced navigation algorithms.

The equations derived here form the foundation for more complex topics such as trajectory optimization, dynamic modeling, and advanced control strategies for differential drive robots.

---

*This document provides a comprehensive mathematical foundation for differential drive robot kinematics, suitable for students, researchers, and practitioners in mobile robotics.*