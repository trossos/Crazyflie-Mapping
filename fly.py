import sys
import time
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.high_level_commander import HighLevelCommander
import tty
import termios

URI      = 'radio://0/80/2M/E7E7E7E701'
STEP     = 0.2
HEIGHT   = 0.5
YAW_STEP = 20

def get_key():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        return sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)

def print_controls():
    print("\\n=== Crazyflie Keyboard Control ===")
    print("  t       -> Takeoff")
    print("  l       -> Land")
    print("  w / s   -> Forward / Back")
    print("  a / d   -> Left / Right")
    print("  r / f   -> Up / Down")
    print("  q / e   -> Rotate left / right")
    print("  x       -> Emergency stop (cuts motors)")
    print("  z       -> Land and quit program")
    print("  h       -> Print controls again")
    print("==================================\\n")

def main():
    cflib.crtp.init_drivers()

    print(f"Connecting to {URI} ...")
    with SyncCrazyflie(URI, cf=Crazyflie(rw_cache='./cache')) as scf:
        print("Connected!")
        hlc = HighLevelCommander(scf.cf)

        print_controls()

        x, y, z = 0.0, 0.0, 0.0
        yaw     = 0.0
        flying  = False
        running = True

        while running:
            key = get_key()

            if key == 't':
                if not flying:
                    z = HEIGHT
                    print(f"Takeoff -> {HEIGHT}m")
                    hlc.takeoff(HEIGHT, 2.0)
                    time.sleep(2.0)
                    flying = True
                    print("Ready")
                else:
                    print("Already flying")

            elif key == 'l':
                if flying:
                    print("Landing...")
                    hlc.land(0.0, 2.0)
                    time.sleep(2.5)
                    flying = False
                    x, y, z, yaw = 0.0, 0.0, 0.0, 0.0
                    print("Landed")
                else:
                    print("Not flying")

            elif key == 'z':
                print("Landing and quitting...")
                if flying:
                    hlc.land(0.0, 2.0)
                    time.sleep(2.5)
                print("Done")
                running = False

            elif key == 'x':
                print("EMERGENCY STOP")
                scf.cf.commander.send_stop_setpoint()
                flying = False
                x, y, z, yaw = 0.0, 0.0, 0.0, 0.0

            elif key == 'h':
                print_controls()

            elif flying:
                moved = True

                if   key == 'w':
                    x += STEP
                    print(f"Forward  -> ({x:.1f}, {y:.1f}, {z:.1f})")
                elif key == 's':
                    x -= STEP
                    print(f"Back     -> ({x:.1f}, {y:.1f}, {z:.1f})")
                elif key == 'a':
                    y += STEP
                    print(f"Left     -> ({x:.1f}, {y:.1f}, {z:.1f})")
                elif key == 'd':
                    y -= STEP
                    print(f"Right    -> ({x:.1f}, {y:.1f}, {z:.1f})")
                elif key == 'r':
                    z += 0.1
                    print(f"Up       -> ({x:.1f}, {y:.1f}, {z:.1f})")
                elif key == 'f':
                    z = max(0.2, z - 0.1)
                    print(f"Down     -> ({x:.1f}, {y:.1f}, {z:.1f})")
                elif key == 'q':
                    yaw += YAW_STEP
                    print(f"Rotate L -> yaw={yaw:.0f}deg")
                elif key == 'e':
                    yaw -= YAW_STEP
                    print(f"Rotate R -> yaw={yaw:.0f}deg")
                else:
                    moved = False

                if moved:
                    hlc.go_to(x, y, z,
                              yaw * 3.14159 / 180.0,
                              0.5,
                              relative=False)
            else:
                if key not in ('t', 'l', 'x', 'z', 'h'):
                    print("Not flying -- press t to takeoff")

if __name__ == '__main__':
    main()