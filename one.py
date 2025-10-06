
import math
import serial
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from collections import deque
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
# ----- CONFIG -----
PORT = 'COM3'   # Change to your Arduino COM port
BAUD = 115200
WINDOW = 200
ser = serial.Serial(PORT, BAUD, timeout=1)
pitch_buf = deque(maxlen=WINDOW)
roll_buf  = deque(maxlen=WINDOW)
yaw_buf   = deque(maxlen=WINDOW)
x_idx     = deque(maxlen=WINDOW)
fig = plt.figure(figsize=(10,6))
# --- Top subplot: Time series of Pitch, Roll & Yaw
ax1 = fig.add_subplot(2,1,1)
(line_pitch,) = ax1.plot([], [], label="Pitch (°)")
(line_roll,)  = ax1.plot([], [], label="Roll (°)")
(line_yaw,)   = ax1.plot([], [], label="Yaw (°)")
ax1.set_xlim(0, WINDOW)
ax1.set_ylim(-180, 180)
ax1.set_xlabel("Samples")
ax1.set_ylabel("Angle (°)")
ax1.set_title("MPU6050 Pitch, Roll & Yaw")
ax1.legend(loc="upper right")
# --- Bottom subplot: 3D chair visualization
ax2 = fig.add_subplot(2,1,2, projection='3d')
ax2.set_xlim(-2, 2)
ax2.set_ylim(-2, 2)
ax2.set_zlim(-2, 2)
ax2.set_xlabel("X")
ax2.set_ylabel("Y")
ax2.set_zlabel("Z")
ax2.set_title("3D Chair Orientation")
# --- Define a simple chair as a combination of boxes (seat, backrest, 4 legs)
def create_chair():
    # Seat
    seat_size = [0.8, 0.8, 0.1]  # width, depth, thickness
    seat = np.array([
        [-seat_size[0]/2, -seat_size[1]/2, 0],
        [ seat_size[0]/2, -seat_size[1]/2, 0],
        [ seat_size[0]/2,  seat_size[1]/2, 0],
        [-seat_size[0]/2,  seat_size[1]/2, 0],
        [-seat_size[0]/2, -seat_size[1]/2, seat_size[2]],
        [ seat_size[0]/2, -seat_size[1]/2, seat_size[2]],
        [ seat_size[0]/2,  seat_size[1]/2, seat_size[2]],
        [-seat_size[0]/2,  seat_size[1]/2, seat_size[2]],
    ])
    # Backrest
    backrest_size = [0.8, 0.1, 1.0]
    backrest = np.array([
        [-backrest_size[0]/2, seat_size[1]/2 - backrest_size[1], seat_size[2]],
        [ backrest_size[0]/2, seat_size[1]/2 - backrest_size[1], seat_size[2]],
        [ backrest_size[0]/2, seat_size[1]/2, seat_size[2]],
        [-backrest_size[0]/2, seat_size[1]/2, seat_size[2]],
        [-backrest_size[0]/2, seat_size[1]/2 - backrest_size[1], seat_size[2] + backrest_size[2]],
        [ backrest_size[0]/2, seat_size[1]/2 - backrest_size[1], seat_size[2] + backrest_size[2]],
        [ backrest_size[0]/2, seat_size[1]/2, seat_size[2] + backrest_size[2]],
        [-backrest_size[0]/2, seat_size[1]/2, seat_size[2] + backrest_size[2]],
    ])
    # Legs (4 boxes)
    leg_size = [0.1, 0.1, 0.5]
    legs = []
    offsets = [[-0.35, -0.35, -leg_size[2]], [0.35, -0.35, -leg_size[2]],
               [-0.35, 0.35, -leg_size[2]], [0.35, 0.35, -leg_size[2]]]
    for ox, oy, oz in offsets:
        leg = np.array([
            [ox - leg_size[0]/2, oy - leg_size[1]/2, oz],
            [ox + leg_size[0]/2, oy - leg_size[1]/2, oz],
            [ox + leg_size[0]/2, oy + leg_size[1]/2, oz],
            [ox - leg_size[0]/2, oy + leg_size[1]/2, oz],
            [ox - leg_size[0]/2, oy - leg_size[1]/2, oz + leg_size[2]],
            [ox + leg_size[0]/2, oy - leg_size[1]/2, oz + leg_size[2]],
            [ox + leg_size[0]/2, oy + leg_size[1]/2, oz + leg_size[2]],
            [ox - leg_size[0]/2, oy + leg_size[1]/2, oz + leg_size[2]],
        ])
        legs.append(leg)
    return seat, backrest, legs
seat_v, back_v, legs_v = create_chair()
def make_faces(v):
    return [
        [v[0], v[1], v[2], v[3]],
        [v[4], v[5], v[6], v[7]],
        [v[0], v[1], v[5], v[4]],
        [v[2], v[3], v[7], v[6]],
        [v[1], v[2], v[6], v[5]],
        [v[4], v[7], v[3], v[0]]
    ]
chair_faces = make_faces(seat_v) + make_faces(back_v)
for leg in legs_v:
    chair_faces += make_faces(leg)
chair = Poly3DCollection(chair_faces, facecolors='orange', edgecolors='k', alpha=0.8)
ax2.add_collection3d(chair)
# --- Rotation matrix for pitch, roll, yaw
def rotation_matrix(pitch, roll, yaw):
    pitch_rad = np.radians(pitch)
    roll_rad  = np.radians(roll)
    yaw_rad   = np.radians(yaw)
    Rx = np.array([
        [1, 0, 0],
        [0, np.cos(roll_rad), -np.sin(roll_rad)],
        [0, np.sin(roll_rad),  np.cos(roll_rad)]
    ])
    Ry = np.array([
        [ np.cos(pitch_rad), 0, np.sin(pitch_rad)],
        [0, 1, 0],
        [-np.sin(pitch_rad), 0, np.cos(pitch_rad)]
    ])
    Rz = np.array([
        [np.cos(yaw_rad), -np.sin(yaw_rad), 0],
        [np.sin(yaw_rad),  np.cos(yaw_rad), 0],
        [0, 0, 1]
    ])
    return Rz @ Ry @ Rx
# --- Parse Arduino line
def parse_line(line):
    try:
        parts = line.strip().split(',')
        if len(parts) != 3:
            return None, None, None
        pitch = float(parts[0])
        roll  = float(parts[1])
        yaw   = float(parts[2])
        return pitch, roll, yaw
    except:
        return None, None, None
def init():
    line_pitch.set_data([], [])
    line_roll.set_data([], [])
    line_yaw.set_data([], [])
    return line_pitch, line_roll, line_yaw, chair
def update(frame):
    global chair
    for _ in range(5):
        raw = ser.readline().decode(errors='ignore')
        if not raw:
            break
        pitch, roll, yaw = parse_line(raw)
        if pitch is None:
            continue
        pitch_buf.append(pitch)
        roll_buf.append(roll)
        yaw_buf.append(yaw)
        x_idx.append(len(x_idx) + 1 if x_idx else 1)
    xs = list(range(len(x_idx)))
    line_pitch.set_data(xs, list(pitch_buf))
    line_roll.set_data(xs, list(roll_buf))
    line_yaw.set_data(xs, list(yaw_buf))
    ax1.set_xlim(max(0, len(xs)-WINDOW), max(WINDOW, len(xs)))
    if pitch_buf and roll_buf and yaw_buf:
        pitch = pitch_buf[-1]
        roll  = roll_buf[-1]
        yaw   = yaw_buf[-1]
        R = rotation_matrix(pitch, roll, yaw)
        # Rotate all chair components
        rotated_vertices = []
        for v in [seat_v, back_v] + legs_v:
            rotated_vertices.append([R @ vertex for vertex in v])
        faces_rot = make_faces(rotated_vertices[0]) + make_faces(rotated_vertices[1])
        for leg in rotated_vertices[2:]:
            faces_rot += make_faces(leg)
        chair.set_verts(faces_rot)
    return line_pitch, line_roll, line_yaw, chair
ani = animation.FuncAnimation(fig, update, init_func=init, interval=30, blit=False)
plt.tight_layout()
plt.show()