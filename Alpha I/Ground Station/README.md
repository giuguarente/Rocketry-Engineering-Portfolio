# Alpha I Ground Station

Run these commands from this folder on Windows with Python installed.

```powershell
python -m pip install -r requirements.txt
python MissionControlSystem_v1.1.py COM4
```

Replace COM4 with the receiver port. The serial link uses 115200 baud. The map requires internet access and requests imagery for the displayed area. The 3D model is generated in Python. SAVE exports a graph and an HTML map to MissionsData. Check coordinates before sharing exports.

## Telemetry

Each CSV row contains six fields in this order.

`roll,pitch,altitude,acceleration,latitude,longitude`

Roll and pitch are in degrees. The receiver rounds the first four values to integers and reports GPS coordinates to six decimal places.

The acceleration channel displays the onboard projection without gravity subtraction. Zero coordinates indicate an unavailable GPS position in the supplied firmware.
