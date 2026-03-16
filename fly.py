import logging
import sys
import tty
import termios
import threading
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.high_level_commander import HighLevelCommander

URI = 'radio://0/80/2M/E7E7E7E701'

HOVER_Z          = 0.5   # must match GAP8 HOVER_Z
MOVE_DIST        = 0.2   # metres per keypress
MOVE_DURATION    = 1.5   # seconds for manual move (slow)
ROTATE_DEG       = 20    # degrees per keypress
HEIGHT_STEP      = 0.1   # metres per up/down keypress

logging.basicConfig(level=logging.ERROR)

# ── terminal raw mode ──────────────────────────────────────────────────────

def get_key():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        return sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)

# ── main ───────────────────────────────────────────────────────────────────

def main():
    cflib.crtp.init_drivers()

    with SyncCrazyflie(URI, cf=Crazyflie(rw_cache='./cache')) as scf:
        commander = HighLevelCommander(scf.cf)

        flying        = False
        autonomous    = False   # when True, GAP8 controls flight
        current_z     = HOVER_Z
        current_yaw   = 0.0

        print("Connected.")
        print()
        print("  t        — takeoff")
        print("  l        — land")
        print("  w/s      — forward/back")
        print("  a/d      — left/right")
        print("  r/f      — up/down")
        print("  q/e      — rotate left/right")
        print("  b    — autonomous ON  (GAP8 takes control)")
        print("  m        — manual   OFF  (take back control, hover in place)")
        print("  x        — emergency stop (cuts motors)")
        print("  z        — land and quit")
        print()

        while True:
            key = get_key()

            if key == 't':
                if not flying:
                    print("Takeoff")
                    commander.takeoff(HOVER_Z, 2.0)
                    flying     = True
                    autonomous = False

            elif key == 'l':
                print("Land")
                commander.land(0.0, 2.0)
                flying     = False
                autonomous = False

            elif key == 'b':
                if flying:
                    print("Autonomous ON")
                    scf.cf.param.set_value('mapper.autonomous', '1')
                    autonomous = True
                else:
                    print("Take off first")

            elif key == 'm':
                print("Manual ON")
                scf.cf.param.set_value('mapper.autonomous', '0')
                autonomous = False
                commander.go_to(0, 0, current_z, current_yaw, 1.0, relative=True)

            elif key == 'x':
                print("EMERGENCY STOP")
                scf.cf.commander.send_stop_setpoint()
                flying     = False
                autonomous = False

            elif key == 'z':
                print("Landing and quitting")
                commander.land(0.0, 2.0)
                import time
                time.sleep(2.5)
                break

            # manual movement — only if flying and not in autonomous mode
            elif not autonomous and flying:

                if key == 'w':
                    commander.go_to(MOVE_DIST, 0, 0, 0,
                                    MOVE_DURATION, relative=True)
                elif key == 's':
                    commander.go_to(-MOVE_DIST, 0, 0, 0,
                                    MOVE_DURATION, relative=True)
                elif key == 'a':
                    commander.go_to(0, MOVE_DIST, 0, 0,
                                    MOVE_DURATION, relative=True)
                elif key == 'd':
                    commander.go_to(0, -MOVE_DIST, 0, 0,
                                    MOVE_DURATION, relative=True)
                elif key == 'r':
                    current_z = min(current_z + HEIGHT_STEP, 2.0)
                    commander.go_to(0, 0, current_z, current_yaw,
                                    1.0, relative=False)
                elif key == 'f':
                    current_z = max(current_z - HEIGHT_STEP, 0.2)
                    commander.go_to(0, 0, current_z, current_yaw,
                                    1.0, relative=False)
                elif key == 'q':
                    current_yaw += ROTATE_DEG
                    commander.go_to(0, 0, current_z, current_yaw,
                                    1.0, relative=False)
                elif key == 'e':
                    current_yaw -= ROTATE_DEG
                    commander.go_to(0, 0, current_z, current_yaw,
                                    1.0, relative=False)

            elif autonomous and key in 'wasdqerf':
                print("Autonomous mode — press 'm' to take manual control")

if __name__ == '__main__':
    main()


## Key points

# **SPACE enables autonomous** — GAP8 starts sending waypoints 3 seconds after boot regardless, but the drone only follows them once you press SPACE. Before that the waypoint task on STM32 still receives and processes them — so make sure you only press SPACE when the drone is airborne and has built some initial map.

# **'m' takes back manual control** — sends a relative `go_to(0,0,0,0)` which cancels any in-progress GoTo and holds position.

# **Manual keys are ignored in autonomous mode** — pressing w/a/s/d while autonomous prints a reminder instead of moving. This prevents accidental conflicting commands.

# **HOVER_Z must match GAP8** — both `fly.py` and `cf_mapping.c` use `0.5m`. If you change one, change both.

# **Suggested first flight sequence:**
# ```
# python3 mapper_node.py     (terminal 1)
# python3 fly.py             (terminal 2)
# t                          takeoff
# [fly manually 10 seconds to build initial map]
# SPACE                      hand over to GAP8
# [watch autonomous exploration in RViz2]
# m                          take back control any time
# z                          land and quit
