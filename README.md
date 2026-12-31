# Rocketry Engineering Portfolio

**Giuseppe Guarente** · Potenza, Italy

I built my first rocket, Alpha I, to see what was happening during flight. Watching the telemetry arrive late on my laptop made me wonder how much of that work I could move on board. That question led me to design Sidereus, a four-layer flight computer, and build a two-axis gimbal to test how it could respond to motion.

| [Alpha I](./Alpha%20I/) | [Sidereus](./Sidereus/) | [Thrust Vector Control](./Thrust%20Vector%20Control/) |
| --- | --- | --- |
| [![Alpha I lifting off](./Alpha%20I/Images/Alpha-I_Launch.png)](./Alpha%20I/) | [<img src="./Sidereus/Images/Sidereus_Overview.jpeg" alt="Assembled Sidereus board" width="800">](./Sidereus/) | [![Two-axis gimbal](./Thrust%20Vector%20Control/Images/TVC_Overview.jpeg)](./Thrust%20Vector%20Control/) |
| Built and flown | Assembled and bench-tested | Bench-tested and simulated |

## Alpha I

I designed the one-meter rocket in OpenRocket, modeled the electronics chassis in Fusion and built a Python ground station to display telemetry during flight. Before launch, I ran 500 Monte Carlo simulations. The mean simulated apogee was 142.7 m.

[OpenRocket design](./Alpha%20I/Simulations/AlphaI.ork) · [Monte Carlo analysis](./Alpha%20I/Simulations/Monte%20Carlo/) · [Recorded flight graphs](./Alpha%20I/Flight%20Data/Alpha_I_Launch_1_GRAPH.png) · [Ground station](./Alpha%20I/Ground%20Station/)

## Sidereus

I designed a 50 × 90 mm PCB in KiCad around an ESP32-S3. The board integrates motion and pressure sensors, satellite positioning and a microSD slot. I assembled the board and used a Wi-Fi dashboard to inspect sensor readings and adjust the servo centers during bench tests.

[Board schematic](./Sidereus/Hardware/Schematics/Sidereus_Schematic.pdf) · [Copper layers](./Sidereus/Hardware/PCB%20Layout/) · [KiCad project](./Sidereus/Hardware/KiCad/) · [Dashboard](./Sidereus/Images/Sidereus_Dashboard.jpeg)

## Two-Axis Thrust Vector Control

I modeled the gimbal in Fusion and printed the mechanical parts. On the bench, I tilted Sidereus and watched the motor mount move in response. In MATLAB and Simulink, I compared the simulated tilt with feedback enabled and with the servos held straight. In-flight stabilization remains untested.

[Mechanical design](./Thrust%20Vector%20Control/CAD/) · [MATLAB script](./Thrust%20Vector%20Control/Simulations/MATLAB/TVC_Simulation.m) · [Simulink model](./Thrust%20Vector%20Control/Simulations/SIMULINK/TVC_Simulation.slx) · [PID comparison](./Thrust%20Vector%20Control/Simulations/Results/PID_Comparison.png)

## Authorship and credits

I developed these projects independently. Joe Barnard’s Scout E inspired the gimbal design. I used ChatGPT and Claude for troubleshooting, code review and parts of the software implementation. The individual project READMEs describe these contributions, including the AI-generated web dashboard and 3D flight visualization.
