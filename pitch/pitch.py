import serial
import matplotlib.pyplot as plt
from collections import deque

# Adjust according to your Arduino port and baud rate
PORT = "COM3"
BAUD = 9600

# Store last 100 pitch readings
pitch_data = deque(maxlen=100)

# Initialize serial connection
ser = serial.Serial(PORT, BAUD, timeout=1)

plt.ion()
fig, ax = plt.subplots()
line, = ax.plot([], [], 'b-', linewidth=2)
ax.set_title("Pitch over Time (2D)")
ax.set_xlabel("Samples")
ax.set_ylabel("Pitch (°)")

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
            if "Pitch:" in parts:
                pitch = float(parts[parts.index("Pitch:") + 1])
            else:
                continue

        pitch_data.append(pitch)

        line.set_data(range(len(pitch_data)), list(pitch_data))
        ax.set_xlim(0, len(pitch_data))
        ax.set_ylim(min(pitch_data, default=0) - 10, max(pitch_data, default=0) + 10)
        plt.pause(0.05)
    except KeyboardInterrupt:
        print("\nStopped by user.")
        break
    except Exception as e:
        print("Error:", e)
