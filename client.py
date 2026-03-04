import socket
import struct
import math
import matplotlib.pyplot as plt
import time

AI_DECK_IP   = "192.168.4.1"
AI_DECK_PORT = 5000
MY_PORT      = 5001

# Confirmed layout from debug: payload starts at byte 4
# ScanPacket_t (packed, 73 bytes):
#   [0]     uint8  num_points
#   [1-20]  float  x[5]
#   [21-40] float  y[5]
#   [41-60] float  z[5]
#   [61-64] float  pose_x
#   [65-68] float  pose_y
#   [69-72] float  pose_yaw
HEADER_SIZE  = 4    # length(2) + route(1) + function(1)
OFF_NUM      = 0
OFF_X        = 1
OFF_Y        = 21
OFF_Z        = 41
OFF_POSE_X   = 61
OFF_POSE_Y   = 65
OFF_POSE_YAW = 69
PAYLOAD_SIZE = 73
CPX_F_APP    = 0x05

SENSOR_NAMES  = ["FRONT", "BACK", "LEFT", "RIGHT", "UP"]
SENSOR_COLORS = ["red",   "blue", "green", "orange", "purple"]

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", MY_PORT))
sock.settimeout(2.0)

print(f"Sending FER magic to {AI_DECK_IP}:{AI_DECK_PORT}...")
sock.sendto(b"FER", (AI_DECK_IP, AI_DECK_PORT))
print("Waiting for data...\n")

plt.ion()
fig, ax = plt.subplots(figsize=(8, 8))

last_draw = 0
DRAW_INTERVAL = 0.5

while True:
    try:
        data, _ = sock.recvfrom(4096)

        # Validate
        if len(data) < HEADER_SIZE + PAYLOAD_SIZE:
            continue
        if data[3] != CPX_F_APP:
            continue

        payload = data[HEADER_SIZE:]

        num = payload[OFF_NUM]
        if num == 0 or num > 5:
            continue

        # Only unpack num valid points
        xs  = list(struct.unpack_from(f"<{num}f", payload, OFF_X))
        ys  = list(struct.unpack_from(f"<{num}f", payload, OFF_Y))
        zs  = list(struct.unpack_from(f"<{num}f", payload, OFF_Z))
        pose_x, pose_y, pose_yaw = struct.unpack_from("<fff", payload, OFF_POSE_X)

        # ── Console ────────────────────────────────────────────────────────────
        print(f"\n--- scan ---")
        print(f"  pose: x={pose_x:.3f}  y={pose_y:.3f}  "
              f"yaw={math.degrees(pose_yaw):.1f}deg")
        print(f"  valid points: {num}")
        for i in range(num):
            dist = math.sqrt(xs[i]**2 + ys[i]**2 + zs[i]**2)
            if zs[i] > 0.01:
                print(f"  [  UP ] z={zs[i]:.3f}m")
            else:
                print(f"  [{SENSOR_NAMES[i]:5s}]  "
                      f"x={xs[i]:+.3f}  y={ys[i]:+.3f}  dist={dist:.3f}m")

        # ── Plot (throttled) ───────────────────────────────────────────────────
        now = time.time()
        if now - last_draw < DRAW_INTERVAL:
            continue
        last_draw = now

        ax.clear()
        ax.set_xlim(-4, 4)
        ax.set_ylim(-4, 4)
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.set_xlabel("X body frame (m)")
        ax.set_ylabel("Y body frame (m)")
        ax.set_title(
            f"pose=({pose_x:.3f}, {pose_y:.3f})  "
            f"yaw={math.degrees(pose_yaw):.1f}deg  "
            f"pts={num}",
            fontsize=11
        )

        # Drone triangle pointing +X (front)
        drone = plt.Polygon(
            [[ 0.20,  0.00],
             [-0.15,  0.15],
             [-0.15, -0.15]],
            closed=True, color='black', zorder=5
        )
        ax.add_patch(drone)
        ax.text( 0.25,  0.05, "FRONT", fontsize=8, color='dimgray')
        ax.text(-0.55,  0.05, "BACK",  fontsize=8, color='dimgray')
        ax.text( 0.05,  0.28, "LEFT",  fontsize=8, color='dimgray')
        ax.text( 0.05, -0.32, "RIGHT", fontsize=8, color='dimgray')

        for i in range(num):
            x = xs[i]
            y = ys[i]
            z = zs[i]
            color = SENSOR_COLORS[i] if i < 5 else 'gray'
            name  = SENSOR_NAMES[i]  if i < 5 else f"pt{i}"
            dist  = math.sqrt(x**2 + y**2 + z**2)

            if z > 0.01:
                ax.text(
                    -3.8, 3.6,
                    f"CEILING: {z:.3f}m",
                    fontsize=10, color=color,
                    bbox=dict(boxstyle='round', facecolor='white',
                              edgecolor=color, alpha=0.9)
                )
            else:
                ax.plot([0, x], [0, y], '--',
                        color=color, alpha=0.4, linewidth=1.5, zorder=2)
                ax.plot(x, y, 'o',
                        color=color, markersize=18, zorder=4,
                        label=f"{name}: {dist:.3f}m")
                ax.text(x, y, f"{dist:.2f}m",
                        ha='center', va='center',
                        fontsize=7, color='white',
                        fontweight='bold', zorder=5)
                ax.annotate(
                    f"({x:+.2f}, {y:+.2f})",
                    xy=(x, y),
                    xytext=(x + 0.15, y + 0.15),
                    fontsize=8, color=color
                )

        ax.legend(loc='lower right', fontsize=9,
                  markerscale=0.6, framealpha=0.9)
        plt.pause(0.01)

    except socket.timeout:
        print("timeout — resending FER...")
        sock.sendto(b"FER", (AI_DECK_IP, AI_DECK_PORT))

    except KeyboardInterrupt:
        print("\nstopped")
        break

plt.ioff()
plt.show()