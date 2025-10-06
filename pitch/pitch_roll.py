import serial
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np

PORT = "COM3"
BAUD = 9600

ser = serial.Serial(PORT, BAUD, timeout=1)

plt.ion()
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.set_xlim(-1, 1)
ax.set_ylim(-1, 1)
ax.set_zlim(-1, 1)
ax.set_title("Pitch and Roll Visualization (3D)")
ax.set_xlabel("X (Roll)")
ax.set_ylabel("Y (Pitch)")
ax.set_zlabel("Z")

# A 3D line representing the device orientation
line, = ax.plot([0, 0], [0, 0], [0, 0], 'r-', linewidth=3)

while True:
    try:
        data = ser.readline().decode().strip()
        if not data:
            continue

        # Try both formats
        if "," in data:
            pitch, roll, yaw = map(float, data.split(","))
        else:
            parts = data.split()
            if "Pitch:" in parts and "Roll:" in parts:
                pitch = float(parts[parts.index("Pitch:") + 1])
                roll = float(parts[parts.index("Roll:") + 1])
            else:
                continue

        # Convert degrees to radians
        pitch_rad = np.radians(pitch)
        roll_rad = np.radians(roll)

        # Compute 3D vector for visualization
        x = np.sin(roll_rad)
        y = np.sin(pitch_rad)
        z = np.cos(pitch_rad) * np.cos(roll_rad)

        line.set_data([0, x], [0, y])
        line.set_3d_properties([0, z])

        plt.pause(0.05)

    except KeyboardInterrupt:
        print("\nStopped by user.")
        break
    except Exception as e:
        print("Error:", e)
