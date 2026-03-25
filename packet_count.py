import socket, struct

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 5001))
sock.settimeout(10.0)
sock.sendto(b"FER", ("192.168.4.1", 5000))

while True:
    try:
        data, _ = sock.recvfrom(4096)
        if data[3] == 11:  # CPX_F_POSE
            payload = data[4:]
            print(f"pose payload size: {len(payload)} bytes (expect 28)")
            if len(payload) >= 28:
                px, py, pyaw, df, db, dl, dr = struct.unpack_from("<7f", payload)
                print(f"  pose=({px:.3f},{py:.3f}) yaw={pyaw:.3f}")
                print(f"  front={df:.3f} back={db:.3f} left={dl:.3f} right={dr:.3f}")
            break
    except socket.timeout:
        sock.sendto(b"FER", ("192.168.4.1", 5000))
