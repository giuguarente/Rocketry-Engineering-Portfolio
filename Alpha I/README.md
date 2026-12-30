# Alpha I

I designed, built and launched Alpha I, a one-meter model rocket, to see what I could learn from a flight while it was still happening. I built an onboard computer to transmit sensor readings by radio and wrote a Python ground station to display them in real time.

[Launch and build photos](./Images/) · [Flight data](./Flight%20Data/) · [Ground station](./Ground%20Station/)

<p align="center">
  <img src="./Images/Alpha-I_LaunchPad.jpeg" width="400">
</p>

## From simulation to flight

I modeled the rocket in OpenRocket and ran 500 Monte Carlo simulations to estimate how much the apogee and landing position could vary. The mean simulated apogee was 142.7 m. The [simulation files](./Simulations/) and [recorded flight data](./Flight%20Data/) are stored separately.

<p align="center">
  <img src="./Simulations/Monte%20Carlo/Simulation-Apogee_Altitude.png" width="45%">
  <img src="./Simulations/Monte%20Carlo/Simulation-Landing-Dispersion.png" width="45%">
</p>


## Fitting the electronics

I designed the avionics chassis in Autodesk Fusion. During assembly, I found that components blocked the mounting holes and that I had underestimated the space the antenna needed. I cut openings in the chassis and nose cone bulkhead to make room. On my next design, I wanted to check those clearances before fabricating the board.

The [CAD folder](./CAD/) contains the chassis, flight computer model and assembly.

## Live telemetry

The flight computer reads an ICM-20948 inertial sensor, an MPL3115A2 barometer and a GPS receiver. A complementary filter combines gyroscope and accelerometer readings to estimate roll and pitch.

The radio receiver forwards six values to the ground station over USB serial. The Python interface plots altitude and acceleration, displays GPS coordinates on a map and rotates a 3D model using the attitude estimates.

The firmware requests sensor updates at 10 Hz and sends packets at a nominal 20 Hz. Consecutive packets can therefore contain the same readings. The acceleration channel includes gravity.

## Exploring the project

| Folder | Contents |
| --- | --- |
| [Firmware](./Firmware/) | Arduino sketches for the flight computer and ground receiver |
| [Ground Station](./Ground%20Station/) | Python interface, dependencies and setup instructions |
| [CAD](./CAD/) | Mechanical design and avionics assembly |
| [Simulations](./Simulations/) | OpenRocket model and Monte Carlo analysis |
| [Flight Data](./Flight%20Data/) | Records from the launch |
| [Images](./Images/) | Photos and project visuals |

To explore the interface without the receiver, follow the [ground station setup instructions](./Ground%20Station/README.md). If the serial port is unavailable, the interface opens without live data.

## Credits

I developed Alpha I independently using OpenRocket, Autodesk Fusion and open-source Arduino and Python libraries. I used AI tools to help troubleshoot the electronics and software, and integrate the 3D viewer.
