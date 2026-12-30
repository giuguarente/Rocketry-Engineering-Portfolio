# Two-Axis Thrust Vector Control

I designed and built a two-axis gimbal to explore how a model rocket could respond to a change in orientation. I tested the mechanism on the bench with my Sidereus flight computer and used MATLAB and Simulink to study how a simulated rocket responded to a brief sideways force.

![Assembled two-axis gimbal]<p align="center">
  <img src="./Images/TVC_Overview.jpeg" width="300">
</p>

[Mechanical design](./CAD/) · [MATLAB script](./Simulations/MATLAB/TVC_Simulation.m) · [Simulink model](./Simulations/Simulink/TVC_Simulation.slx) · [All simulation results](./Simulations/Results/)

## Mechanical design

I modeled the gimbal in Autodesk Fusion. Two servos move the motor mount about perpendicular axes.

| Gimbal in Autodesk Fusion | Exploded view |
| --- | --- |
| ![CAD model of the assembled gimbal](./Images/TVC_CAD.png) | ![Exploded view of the gimbal components](./Images/TVC_Exploded.png) |

## Bench test with Sidereus

I tilted the Sidereus board and watched the gimbal move in response to the measured tilt. This test confirmed that the board could drive the mechanism. In-flight stabilization remains untested.

| 3D-printed components | Bench test |
| --- | --- |
| ![Individual 3D-printed gimbal parts](./Images/TVC_Components.jpeg) | ![Gimbal connected to the Sidereus flight computer during testing](./Images/TVC_Testing.jpeg) |

## How the simulation works

The Simulink model represents tilt about two axes and vertical motion. It uses a separate PID controller for each tilt axis and accounts for servo response time, travel and speed limits. It does not model roll or horizontal trajectory.

[![Simulink block diagram showing the two control loops and vertical motion](./Simulations/Results/Simulink_Model.png)](./Simulations/Results/Simulink_Model.png)

## Reading the results

### What happens when the rocket is disturbed?

The simulation applies a brief lateral load during the first burn. The dashed curve shows the calculated tilt with the servos held straight. The solid curve shows the response with feedback enabled. The vertical markers indicate when the load starts and ends.

![Simulated tilt with and without PID feedback](./Simulations/Results/PID_Comparison.png)

### How closely do the servos follow the commands?

The plot compares the commanded angles with the simulated servo angles on both axes. The vertical gap between each pair of curves shows the difference in degrees at a given moment.

![Commanded and simulated servo angles on both axes](./Simulations/Results/Servo_Response.png)

### Vertical motion and 3D replay

The replay uses the simulated position and orientation to animate the rocket alongside its altitude history.

| Altitude over time | Flight replay |
| --- | --- |
| ![Simulated altitude over time](./Simulations/Results/Altitude.png) | ![MATLAB 3D flight visualization](./Simulations/Results/Flight_Visualization.png) |

## Running the simulation

1. Open MATLAB with Simulink installed. Set the current folder to a writable working directory.
2. Open [TVC_Simulation.m](./Simulations/MATLAB/TVC_Simulation.m) and run the entire script.
3. The script builds and saves a new Simulink model in the current folder, runs the simulation and opens the results. Use **Play** or drag the slider to inspect the replay.

To inspect the block diagram without regenerating it, open the [saved Simulink model](./Simulations/Simulink/TVC_Simulation.slx) directly. The exported plots are available in [Results](./Simulations/Results/) without MATLAB.

## Credits and sources

- Joe Barnard’s Scout E inspired the gimbal design. I modeled the mechanical parts from scratch in Autodesk Fusion.
- The simulation uses [TSP E12 thrust data from ThrustCurve](https://www.thrustcurve.org/motors/TSP/E12/) contributed by Teodor Stanculeasa in July 2024 (simulation file ID `66a2fc03d1517d00027c4057`).
- The MATLAB code for the 3D flight visualization was generated using AI.
