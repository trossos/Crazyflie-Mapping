import socket
import struct
import numpy as np

AI_DECK_IP = "192.168.4.1"
MY_PORT    = 5001
CPX_F_MAP  = 10
CPX_F_POSE = 11
MAP_SIZE   = 200

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", MY_PORT))
sock.settimeout(10.0)

print("Sending FER...")
sock.sendto(b"FER", (AI_DECK_IP, 5000))

grid = np.zeros((MAP_SIZE, MAP_SIZE), dtype=np.int8)
rows_received = set()

import time
start = time.time()

while time.time() - start < 20:
    try:
        data, _ = sock.recvfrom(4096)
        if len(data) < 4:
            continue
        fn = data[3]
        if fn == CPX_F_MAP:
            payload = data[4:]
            if len(payload) < 3 + MAP_SIZE:
                continue
            row = payload[2]
            row_data = struct.unpack_from(f"<{MAP_SIZE}b", payload, 3)
            grid[row, :] = row_data
            rows_received.add(row)

        elif fn == CPX_F_POSE:
            px, py, pyaw = struct.unpack_from("<fff", data, 4)

            # Calculate where cells SHOULD be written
            gx0 = int(100 + px / 0.05)
            gy0 = int(100 + py / 0.05)
            print(f"  pose=({px:.2f},{py:.2f}) drone_cell=({gx0},{gy0})")

        if len(rows_received) == MAP_SIZE:
            print(f"\\n=== Full map received ===")
            print(f"Non-zero cells total: {np.count_nonzero(grid)}")
            print(f"Grid min={grid.min()} max={grid.max()}")

            # Print region around where drone should be writing
            # Drone at (-0.80,-1.15) → grid (84,77)
            # Check rows 70-90, cols 75-105
            print(f"\\nGrid slice rows 70-90, cols 75-105:")
            for r in range(70, 90):
                row_slice = grid[r, 75:105]
                nz = np.where(row_slice != 0)[0]
                if len(nz) > 0:
                    print(f"  row={r}: {list(row_slice)}")
                else:
                    print(f"  row={r}: all zero")

            # Also dump entire grid non-zero locations
            nz_r, nz_c = np.where(grid != 0)
            if len(nz_r) > 0:
                print(f"\\nAll non-zero (row,col,val):")
                for r, c in zip(nz_r[:30], nz_c[:30]):
                    print(f"  ({r},{c}) = {grid[r,c]}")
            else:
                print("\\nEntire grid is zero — map_update is not writing")

            rows_received.clear()

    except socket.timeout:
        print("timeout -- resending FER")
        sock.sendto(b"FER", (AI_DECK_IP, 5000))