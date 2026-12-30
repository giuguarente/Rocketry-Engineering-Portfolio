import sys
import os
import time
import math
import serial
import pyqtgraph as pg
import pyqtgraph.opengl as gl
import numpy as np
from queue import Queue
from threading import Thread
from PyQt5 import QtWidgets, QtCore, QtWebEngineWidgets
from PyQt5.QtGui import QPixmap, QIcon, QFont
from pyqtgraph.exporters import ImageExporter

#paths
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
BASE_EXPORT_DIR = os.path.join(BASE_DIR, "MissionsData")
os.makedirs(BASE_EXPORT_DIR, exist_ok=True)
LOGO_PATH = os.path.join(BASE_DIR, "Assets", "RocketLogoV1_WhiteTransparent.webp")
ICON_PATH = os.path.join(BASE_DIR, "Assets", "RocketLogoV1_Transparent.png")
if not os.path.isfile(ICON_PATH):
    ICON_PATH = LOGO_PATH


app = QtWidgets.QApplication(sys.argv)

#mission name
mission_name, ok = QtWidgets.QInputDialog.getText(
    None, "Mission Name", "Enter mission name:"
)
if not ok or mission_name.strip() == "":
    mission_name = "MISSION"
mission_name = "".join(c if c.isalnum() or c in "-_" else "_" for c in mission_name.strip())
MISSION_DIR = os.path.join(BASE_EXPORT_DIR, mission_name)
os.makedirs(MISSION_DIR, exist_ok=True)

#state
running      = False
start_time   = 0
latest_lat   = 38.111
latest_lon   = 13.361
latest_roll  = 0.0
latest_pitch = 0.0
alt, acc, tlist = [], [], []

#serial
port = sys.argv[1] if len(sys.argv) > 1 else "COM4"
try:
    ser = serial.Serial(port, 115200, timeout=1)
except serial.SerialException:
    ser = None
else:
    time.sleep(2)
data_queue = Queue()

def serial_reader():
    while True:
        try:
            line = ser.readline().decode().strip()
            if line:
                parts = line.split(',')
                if len(parts) == 6 and running:
                    data_queue.put(parts)

        except UnicodeDecodeError:
            continue

if ser is not None:
    Thread(target=serial_reader, daemon=True).start()

#window
window = QtWidgets.QWidget()
window.setWindowTitle("MISSION CONTROL SYSTEM")
window.setWindowIcon(QIcon(ICON_PATH))
app.setWindowIcon(QIcon(ICON_PATH))
window.resize(1920, 1080)
window.setStyleSheet("""
QWidget {
    background-color: #080812;
    color: #FFFFFF;
    font-size: 12px;
}
QPushButton {
    background-color: #0F0F1A;
    border: 2px solid #FFFFFF;
    color: #FFFFFF;
    padding: 15px;
    border-radius: 18px;
}
QPushButton:hover   { background-color: #231E38; }
QPushButton:pressed { background-color: #1E193B; }
""")

#titles
logo = QtWidgets.QLabel()
pix = QPixmap(LOGO_PATH).scaled(160, 150, QtCore.Qt.KeepAspectRatio)
logo.setPixmap(pix)


title = QtWidgets.QLabel(f"MISSION: {mission_name}")
title.setStyleSheet("color:#FFFFFF; font-size:30px;")
title.setFont(QFont("Science Gothic", QFont.Bold))

gps_label = QtWidgets.QLabel("● GPS WAITING")
gps_label.setStyleSheet("color:#00ff88; font-weight:bold;")



start_btn = QtWidgets.QPushButton("START")
stop_btn  = QtWidgets.QPushButton("STOP")
save_btn  = QtWidgets.QPushButton("SAVE")

def enable_capture():
    global running
    running = True

def start():
    global running, start_time, alt, acc, tlist
    alt.clear(); acc.clear(); tlist.clear()
    curve1.clear(); curve2.clear()
    gps_label.setText("● GPS WAITING")
    running = False
    start_time = time.time()
    QtCore.QTimer.singleShot(2000, enable_capture)

def stop():
    global running
    running = False

start_btn.clicked.connect(start)
stop_btn.clicked.connect(stop)

#graphs
graph = pg.GraphicsLayoutWidget()
graph.setBackground("#080812")

plot1 = graph.addPlot()
plot1.showGrid(x=True, y=True, alpha=0.25)
plot1.setTitle("ALTITUDE", color="#FFFFFF", size="12pt")
plot1.getAxis('left').setTextPen('#FFFFFF')
plot1.getAxis('bottom').setTextPen('#FFFFFF')
curve1 = plot1.plot(pen=pg.mkPen('#00F5FF', width=2))

graph.nextRow()

plot2 = graph.addPlot()
plot2.showGrid(x=True, y=True, alpha=0.25)
plot2.setTitle("ACCELERATION", color="#FFFFFF", size="12pt")
plot2.getAxis('left').setTextPen('#FFFFFF')
plot2.getAxis('bottom').setTextPen('#FFFFFF')
curve2 = plot2.plot(pen=pg.mkPen('#FF2E63', width=2))

#map
def generate_map_html(lat, lon):
    return f"""<!DOCTYPE html><html>
<head>
<meta charset="utf-8"/>
<link rel="stylesheet" href="https://unpkg.com/leaflet/dist/leaflet.css"/>
<script src="https://unpkg.com/leaflet/dist/leaflet.js"></script>
<style>
html,body{{margin:0;height:100%;background:#0a0d12;}}
#map{{height:100%;width:100%;}}
#coords{{position:absolute;bottom:10px;right:12px;z-index:9999;font-size:13px;
  color:#FFF;background:rgba(0,0,0,0.6);padding:5px 8px;border-radius:6px;pointer-events:none;}}
.pin{{width:16px;height:16px;background:#C8ACD6;border:2px solid #fff;
  border-radius:50%;box-shadow:0 0 10px rgba(0,229,255,0.8);}}
</style>
</head>
<body>
<div id="map"></div>
<div id="coords">LAT: {lat:.4f} , LON: {lon:.4f}</div>
<script>
var map=L.map('map').setView([{lat},{lon}],14);
L.tileLayer(
  'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{{z}}/{{y}}/{{x}}',
  {{maxZoom:19}}).addTo(map);
var marker=L.marker([{lat},{lon}]).addTo(map);
function updateMap(lat,lon){{
  marker.setLatLng([lat,lon]);
  map.setView([lat,lon]);
  document.getElementById('coords').innerText=
    'LAT: '+lat.toFixed(4)+' , LON: '+lon.toFixed(4);
}}
</script>
</body></html>"""

map_view = QtWebEngineWidgets.QWebEngineView()
map_view.setHtml(generate_map_html(latest_lat, latest_lon))
map_view.setMinimumHeight(280)
map_view.setMaximumHeight(380)



#3d model
def make_cylinder(r_top, r_bot, z_top, z_bot, cols=24, color=(0.78,0.67,0.84,1.0)):
    verts = []
    faces = []

    for i in range(cols):
        a0 = 2*math.pi * i     / cols
        a1 = 2*math.pi * (i+1) / cols
        verts.append([r_top*math.cos(a0), r_top*math.sin(a0), z_top])
        verts.append([r_top*math.cos(a1), r_top*math.sin(a1), z_top])
        verts.append([r_bot*math.cos(a0), r_bot*math.sin(a0), z_bot])
        verts.append([r_bot*math.cos(a1), r_bot*math.sin(a1), z_bot])

        b = 4*i
        faces.append([b,   b+1, b+2])
        faces.append([b+1, b+3, b+2])

    verts = np.array(verts, dtype=np.float32)
    faces = np.array(faces, dtype=np.int32)
    md = gl.MeshData(vertexes=verts, faces=faces)
    item = gl.GLMeshItem(meshdata=md, smooth=True, drawEdges=False,
                         shader='shaded', glOptions='opaque')
    item.setColor(color)
    return item


def make_disk(r, z, cols=24, color=(0.78,0.67,0.84,1.0)):
    verts = [[0.0, 0.0, z]]
    for i in range(cols):
        a = 2*math.pi * i / cols
        verts.append([r*math.cos(a), r*math.sin(a), z])
    verts = np.array(verts, dtype=np.float32)
    faces = []
    for i in range(1, cols):
        faces.append([0, i, i+1])
    faces.append([0, cols, 1])
    faces = np.array(faces, dtype=np.int32)
    md = gl.MeshData(vertexes=verts, faces=faces)
    item = gl.GLMeshItem(meshdata=md, smooth=False, drawEdges=False,
                         shader='shaded', glOptions='opaque')
    item.setColor(color)
    return item


def make_nosecone(r_base, z_base, z_tip, cols=24, rows=20,
                  color=(0.85,0.85,0.90,1.0)):
    verts = []
    faces = []
    height = z_tip - z_base

    for j in range(rows):
        t0 = j     / rows
        t1 = (j+1) / rows
        r0 = r_base * (1 - t0**0.6)
        r1 = r_base * (1 - t1**0.6)
        z0 = z_base + t0 * height
        z1 = z_base + t1 * height

        for i in range(cols):
            a0 = 2*math.pi * i     / cols
            a1 = 2*math.pi * (i+1) / cols
            b = len(verts)
            verts += [
                [r0*math.cos(a0), r0*math.sin(a0), z0],
                [r0*math.cos(a1), r0*math.sin(a1), z0],
                [r1*math.cos(a0), r1*math.sin(a0), z1],
                [r1*math.cos(a1), r1*math.sin(a1), z1],
            ]
            faces += [[b, b+1, b+2], [b+1, b+3, b+2]]

    verts = np.array(verts, dtype=np.float32)
    faces = np.array(faces, dtype=np.int32)
    md = gl.MeshData(vertexes=verts, faces=faces)
    item = gl.GLMeshItem(meshdata=md, smooth=True, drawEdges=False,
                         shader='shaded', glOptions='opaque')
    item.setColor(color)
    return item


def make_fin(angle_deg, r_body, color=(0.60, 0.55, 0.78, 1.0)):
    a   = math.radians(angle_deg)
    perp = np.array([-math.sin(a), math.cos(a), 0], dtype=np.float32)

    def pt(rx, rz):
        return [rx * math.cos(a), rx * math.sin(a), rz]

    z_top_inner = -0.8
    z_bot_inner = -2.8
    z_top_outer = -1.6
    z_bot_outer = -3.5

    r_inner = r_body
    r_outer = r_body + 1.05

    verts_mid = np.array([
        pt(r_inner, z_top_inner),
        pt(r_inner, z_bot_inner),
        pt(r_outer, z_bot_outer),
        pt(r_outer, z_top_outer),
    ], dtype=np.float32)

    offset = 0.045
    v_f = verts_mid + perp * offset
    v_b = verts_mid - perp * offset
    all_v = np.vstack([v_f, v_b])

    faces = np.array([
        [0, 1, 2], [0, 2, 3],
        [4, 6, 5], [4, 7, 6],
        [0, 4, 1], [4, 5, 1],
        [3, 2, 7], [2, 6, 7],
        [0, 3, 4], [3, 7, 4],
        [1, 5, 2], [5, 6, 2],
    ], dtype=np.int32)

    md = gl.MeshData(vertexes=all_v, faces=faces)
    item = gl.GLMeshItem(meshdata=md, smooth=False, drawEdges=False,
                         shader='shaded', glOptions='opaque')
    item.setColor(color)
    return item


def make_wireframe_ring(r, z, cols=24, color=(0.0, 0.85, 1.0, 0.6)):
    pts = []
    for i in range(cols+1):
        a = 2*math.pi * i / cols
        pts.append([r*math.cos(a), r*math.sin(a), z])
    pts = np.array(pts, dtype=np.float32)
    item = gl.GLLinePlotItem(pos=pts, color=color, width=1.5,
                             antialias=True, mode='line_strip')
    return item


def make_vertical_lines(r, z_bot, z_top, cols=24,
                        color=(0.0, 0.85, 1.0, 0.25)):
    items = []
    for i in range(cols):
        a = 2*math.pi * i / cols
        x, y = r*math.cos(a), r*math.sin(a)
        pts = np.array([[x,y,z_bot],[x,y,z_top]], dtype=np.float32)
        items.append(gl.GLLinePlotItem(pos=pts, color=color, width=1.0,
                                       antialias=True, mode='line_strip'))
    return items


C_BODY    = (0.72, 0.72, 0.78, 1.0)
C_DARK    = (0.28, 0.28, 0.35, 1.0)
C_NOSE    = (0.88, 0.88, 0.92, 1.0)
C_FIN     = (0.55, 0.52, 0.72, 1.0)
C_NOZZLE  = (0.22, 0.22, 0.28, 1.0)
C_RING    = (0.55, 0.30, 0.10, 1.0)

R   = 0.42
COLS = 32

all_parts = []

all_parts.append(make_cylinder(R, R,  3.5, 1.2, COLS, C_BODY))
all_parts.append(make_cylinder(R, R,  1.2,-1.0, COLS, C_DARK))
all_parts.append(make_cylinder(R, R, -1.0,-2.8, COLS, C_BODY))

for z_band in [1.2, -1.0]:
    all_parts.append(make_cylinder(R+0.015, R+0.015, z_band+0.06, z_band-0.06,
                                   COLS, C_RING))

all_parts.append(make_nosecone(R, 3.5, 6.2, COLS, 30, C_NOSE))
all_parts.append(make_disk(R, 3.5, COLS, C_BODY))

all_parts.append(make_cylinder(R, R,       -2.8, -3.2, COLS, C_DARK))
all_parts.append(make_cylinder(R, R*1.55,  -3.2, -4.0, COLS, C_NOZZLE))
all_parts.append(make_cylinder(R*0.30, R*0.80, -3.2, -4.2, COLS, C_NOZZLE))
all_parts.append(make_disk(R*0.30, -4.2, COLS, C_NOZZLE))

for ang in [0, 90, 180, 270]:
    all_parts.append(make_fin(ang, R, color=C_FIN))

for z_ring in [3.5, 1.2, -1.0, -2.8]:
    all_parts.append(make_wireframe_ring(R + 0.02, z_ring, COLS,
                                          color=(0.0, 0.9, 1.0, 0.55)))
all_parts.append(make_wireframe_ring(R*1.56, -4.0, COLS,
                                      color=(0.0, 0.9, 1.0, 0.35)))

for wl in make_vertical_lines(R + 0.025, -2.8, 3.5, 16,
                               color=(0.0, 0.85, 1.0, 0.18)):
    all_parts.append(wl)

viewer3d = gl.GLViewWidget()
viewer3d.setBackgroundColor((8, 8, 18, 255))
viewer3d.setCameraPosition(distance=18, elevation=15, azimuth=30)
viewer3d.setMinimumHeight(300)

grid = gl.GLGridItem()
grid.setSize(20, 20)
grid.setSpacing(1, 1)
grid.setColor((30, 60, 80, 60))
grid.translate(0, 0, -5)
viewer3d.addItem(grid)

ax = gl.GLAxisItem()
ax.setSize(2, 2, 2)
viewer3d.addItem(ax)

for part in all_parts:
    viewer3d.addItem(part)

attitude_label = QtWidgets.QLabel("ROLL  +0.0°     PITCH  +0.0°")
attitude_label.setAlignment(QtCore.Qt.AlignCenter)
attitude_label.setStyleSheet(
    "color:#00d4ff; font-family:'Courier New'; font-size:11px;"
    "background:#060610; padding:4px; border-top:1px solid rgba(0,229,255,0.3);"
)

viewer_box = QtWidgets.QWidget()
viewer_box.setStyleSheet(
    "border:1px solid rgba(0,229,255,0.5); border-radius:8px; background:#060610;"
)
vb_lay = QtWidgets.QVBoxLayout(viewer_box)
vb_lay.setContentsMargins(0,0,0,0)
vb_lay.setSpacing(0)

viewer_title = QtWidgets.QLabel("  ◈  ATTITUDE  —  3D RENDER")
viewer_title.setFixedHeight(20)
viewer_title.setStyleSheet(
    "color:#39ff14; font-family:'Courier New'; font-size:9px; font-weight:bold;"
    "background:#0d1020; padding:2px 8px;"
    "border-bottom:1px solid rgba(0,229,255,0.3); border:none;"
)
attitude_label.setFixedHeight(18)
attitude_label.setStyleSheet(
    "color:#00d4ff; font-family:'Courier New'; font-size:9px;"
    "background:#060610; padding:1px 8px;"
    "border-top:1px solid rgba(0,229,255,0.3);"
)
vb_lay.addWidget(viewer_title)
vb_lay.addWidget(viewer3d)
vb_lay.addWidget(attitude_label)

#save
def save_all():
    exporter = ImageExporter(graph.scene())
    exporter.parameters()['width']  = 3840
    exporter.parameters()['height'] = 2160
    exporter.export(os.path.join(MISSION_DIR, f"{mission_name}_GRAPH.png"))
    with open(os.path.join(MISSION_DIR, f"{mission_name}_MAP.html"), "w", encoding="utf-8") as f:
        f.write(generate_map_html(latest_lat, latest_lon))

save_btn.clicked.connect(save_all)

header_lay = QtWidgets.QHBoxLayout()
header_lay.addWidget(logo)
header_lay.addWidget(title)
header_lay.addStretch()
header_lay.addWidget(start_btn)
header_lay.addWidget(stop_btn)
header_lay.addWidget(save_btn)
header_lay.addWidget(gps_label)

BORDER_CSS = (
    "border: 1.5px solid #00F5FF;"
    "border-radius: 12px;"
    "background: #080812;"
)

left_frame = QtWidgets.QFrame()
left_frame.setStyleSheet(BORDER_CSS)
left_frame_lay = QtWidgets.QVBoxLayout(left_frame)
left_frame_lay.setContentsMargins(4, 4, 4, 4)
left_frame_lay.setSpacing(0)
left_frame_lay.addWidget(graph)

right_inner = QtWidgets.QVBoxLayout()
right_inner.setSpacing(8)
right_inner.addWidget(map_view,   stretch=2)
right_inner.addWidget(viewer_box, stretch=3)

right_frame = QtWidgets.QFrame()
right_frame.setStyleSheet(BORDER_CSS)
right_frame_lay = QtWidgets.QVBoxLayout(right_frame)
right_frame_lay.setContentsMargins(4, 4, 4, 4)
right_frame_lay.setSpacing(0)
right_frame_lay.addLayout(right_inner)

content = QtWidgets.QHBoxLayout()
content.setSpacing(10)
content.addWidget(left_frame,  stretch=3)
content.addWidget(right_frame, stretch=2)

main = QtWidgets.QVBoxLayout()
main.addLayout(header_lay)
main.addSpacing(8)
main.addLayout(content)

window.setLayout(main)
window.show()

#loop updt
def apply_rotation(parts, roll_deg, pitch_deg):

    roll  = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)

    Rx = np.array([
        [1,           0,            0],
        [0,  math.cos(pitch), -math.sin(pitch)],
        [0,  math.sin(pitch),  math.cos(pitch)],
    ], dtype=np.float32)

    Ry = np.array([
        [ math.cos(roll), 0, math.sin(roll)],
        [0,               1, 0             ],
        [-math.sin(roll), 0, math.cos(roll)],
    ], dtype=np.float32)

    R_mat = Ry @ Rx

    m = np.eye(4, dtype=np.float32)
    m[:3,:3] = R_mat

    from PyQt5.QtGui import QMatrix4x4
    qt_mat = QMatrix4x4(m.flatten().tolist())

    for part in parts:
        part.setTransform(qt_mat)


def update():
    global latest_lat, latest_lon, latest_roll, latest_pitch

    if not running:
        return

    while not data_queue.empty():
        parts_data = data_queue.get()
        try:
            latest_roll  = float(parts_data[0])
            latest_pitch = float(parts_data[1])
            latest_lat   = float(parts_data[4])
            latest_lon   = float(parts_data[5])

            t = time.time() - start_time
            alt.append(float(parts_data[2]))
            acc.append(float(parts_data[3]))
            tlist.append(t)

            curve1.setData(tlist, alt)
            curve2.setData(tlist, acc)

            valid = (-90 <= latest_lat <= 90 and -180 <= latest_lon <= 180
                     and (latest_lat, latest_lon) != (0, 0))
            gps_label.setText("● GPS COORDINATES" if valid else "● GPS WAITING")
            if valid:
                map_view.page().runJavaScript(
                    f"updateMap({latest_lat},{latest_lon});"
                )

            apply_rotation(all_parts, latest_roll, latest_pitch)

            attitude_label.setText(
                f"ROLL  {latest_roll:+.1f}°     PITCH  {latest_pitch:+.1f}°"
            )

        except Exception as e:
            print(f"[UPDATE ERROR] {e}")

timer = QtCore.QTimer()
timer.timeout.connect(update)
timer.start(20)

sys.exit(app.exec_())
