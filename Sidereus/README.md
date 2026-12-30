# Sidereus V1.0

**Four-layer flight computer · 50 × 90 mm · Bench prototype**

I designed and assembled Sidereus after flying Alpha I. During that flight, the data on my ground station lagged behind the rocket. For my next design, I wanted to process sensor readings on board, record data locally and test how the computer could respond to changes in orientation.

[Hardware files](./Hardware/) · [Bench firmware](./Firmware/Sidereus_WiFi_Test.ino/) · [Project photos](./Images/)

![Assembled Sidereus flight computer]<p align="center">
  <img src="./Images/Sidereus_Overview.jpeg" width="300">
</p>

## Board design

I designed the PCB in KiCad and had it fabricated by JLCPCB. I used the two outer layers for components and signal routing, with an internal ground plane and a separate power layer.

| Subsystem | Hardware |
| --- | --- |
| Processing and Wi-Fi | ESP32-S3-WROOM-1U-N16R8 |
| Motion sensing | ICM-42686-P accelerometer and gyroscope |
| Barometric sensing | BMP585 |
| Satellite positioning | SAM-M8Q |
| Local storage | microSD slot |
| Power | 3.3 V logic and 6 V servo supplies |

## Bench testing

The first time I tilted the board and saw the two-axis gimbal move in response, I could see the sensor readings translate into physical motion. This test demonstrated the connection between the board and the gimbal. In-flight stabilization and autonomous landing remain development goals.

I used the Wi-Fi dashboard to view sensor readings, calibrate the sensors and adjust the servo center offsets. The [firmware folder](./Firmware/) contains the Arduino bench sketch and local setup instructions.

![Sidereus Wi-Fi dashboard for bench testing]<p align="center">
  <img src="./Images/Sidereus_Dashboard.jpeg" width="300">
</p>

## Hardware files

| Folder | Contents |
| --- | --- |
| [Schematics](./Hardware/Schematics/) | Circuit diagrams in PDF format |
| [PCB layout](./Hardware/PCB%20Layout/) | Four copper layers in PDF format |
| [KiCad](./Hardware/KiCad/) | Editable schematic, PCB and design rules |
| [Gerber](./Hardware/Gerber/) | Fabrication files |
| [BOM](./Hardware/BOM/) | Component list |

## Credits

I designed, assembled and tested Sidereus independently. I used ChatGPT and Claude for troubleshooting, firmware review and Wi-Fi connectivity. The embedded web dashboard was generated using AI.
