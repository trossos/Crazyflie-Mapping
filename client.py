import socket
import struct
import numpy as np
import matplotlib.pyplot as plt

AI_DECK_IP   = "192.168.4.1"
AI_DECK_PORT = 5000
MY_PORT      = 5001

MAP_SIZE      = 200
MAP_RES       = 0.05
MAP_ORIGIN    = 100
CPX_F_MAP     = 10
CPX_F_POSE    = 11
MAP_DELTA_END = 255

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", MY_PORT))
sock.settimeout(10.0)

print("Sending FER...")
sock.sendto(b"FER", (AI_DECK_IP, AI_DECK_PORT))
print("Waiting for map...\\n")

grid      = np.zeros((MAP_SIZE, MAP_SIZE), dtype=np.float32)
pose      = (0.0, 0.0, 0.0)
last_scan = {}

plt.ion()
fig, ax = plt.subplots(figsize=(9, 9))

SENSOR_CFG = {
    'FRONT': ( 1,  0),
    'BACK':  (-1,  0),
    'LEFT':  ( 0,  1),
    'RIGHT': ( 0, -1),
}
SENSOR_COLORS = {
    'FRONT': 'lime',
    'BACK':  'cyan',
    'LEFT':  'magenta',
    'RIGHT': 'yellow',
}

def draw_map():
    px, py, pyaw = pose
    extent = [
        -MAP_ORIGIN * MAP_RES,  MAP_ORIGIN * MAP_RES,
        -MAP_ORIGIN * MAP_RES,  MAP_ORIGIN * MAP_RES,
    ]

    ax.clear()
    ax.imshow(
        grid,
        origin='lower',
        cmap='coolwarm',
        vmin=-100, vmax=100,
        extent=extent,
        interpolation='nearest'
    )

    # Drone marker
    ax.plot(px, py, 'k^', markersize=10, zorder=6, label='Drone')

    # Heading arrow
    ax.annotate('',
        xy=(px + 0.25 * np.cos(pyaw),
            py + 0.25 * np.sin(pyaw)),
        xytext=(px, py),
        arrowprops=dict(arrowstyle='->', color='black', lw=2),
        zorder=7
    )

    # Wall markers from latest scan
    cos_y = np.cos(pyaw)
    sin_y = np.sin(pyaw)
    for name, dist in last_scan.items():
        if name not in SENSOR_CFG or dist < 0.01:
            continue
        bx, by = SENSOR_CFG[name]
        wx = px + (bx * dist) * cos_y - (by * dist) * sin_y
        wy = py + (bx * dist) * sin_y + (by * dist) * cos_y
        ax.plot(wx, wy, 'x',
                markersize=14, markeredgewidth=3,
                color=SENSOR_COLORS[name], zorder=8,
                label=f'{name} {dist:.2f}m')
        ax.annotate(f'{name}\\n{dist:.2f}m',
                    xy=(wx, wy),
                    xytext=(wx + 0.08, wy + 0.08),
                    fontsize=7,
                    color=SENSOR_COLORS[name],
                    zorder=9)

    ax.set_xlim(-MAP_ORIGIN * MAP_RES, MAP_ORIGIN * MAP_RES)
    ax.set_ylim(-MAP_ORIGIN * MAP_RES, MAP_ORIGIN * MAP_RES)
    ax.set_title(
        f"Occupancy Map  pose=({px:.2f}, {py:.2f})  "
        f"yaw={np.degrees(pyaw):.1f}deg  "
        f"nz={int(np.count_nonzero(grid))}",
        fontsize=10
    )
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.legend(loc='upper right', fontsize=7, markerscale=0.8)
    ax.grid(True, alpha=0.2, color='gray')
    ax.text(
        MAP_ORIGIN * MAP_RES - 0.1,
        -MAP_ORIGIN * MAP_RES + 0.1,
        "BLUE=free  RED=wall  WHITE=unknown",
        fontsize=7, ha='right', va='bottom',
        bbox=dict(boxstyle='round', facecolor='white', alpha=0.7)
    )
    plt.pause(0.01)

while True:
    try:
        data, _ = sock.recvfrom(4096)
        if len(data) < 4:
            continue

        fn      = data[3]
        payload = data[4:]

        if fn == CPX_F_MAP:
            if len(payload) < 3:
                continue
            row = payload[2]

            if row == MAP_DELTA_END:
                # Full delta received — redraw
                draw_map()
            else:
                if len(payload) >= 3 + MAP_SIZE:
                    row_data = struct.unpack_from(f"<{MAP_SIZE}b", payload, 3)
                    grid[row, :] = row_data

        elif fn == CPX_F_POSE:
            if len(payload) >= 28:
                px, py, pyaw, df, db, dl, dr = struct.unpack_from("<7f", payload, 0)
                pose = (px, py, pyaw)
                last_scan = {}
                if df > 0.01: last_scan['FRONT'] = df
                if db > 0.01: last_scan['BACK']  = db
                if dl > 0.01: last_scan['LEFT']  = dl
                if dr > 0.01: last_scan['RIGHT'] = dr

    except socket.timeout:
        print("timeout — resending FER")
        sock.sendto(b"FER", (AI_DECK_IP, AI_DECK_PORT))

    except KeyboardInterrupt:
        print("stopped")
        break

plt.ioff()
plt.show()