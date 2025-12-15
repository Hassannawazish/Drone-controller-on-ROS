#!/usr/bin/env python3
import time
from pyardrone import ARDrone

def main():
    drone = ARDrone()                 # connects to 192.168.1.1 by default
    drone.navdata_ready.wait()        # wait until NavData is ready

    while not drone.state.fly_mask:
        drone.takeoff()
        time.sleep(0.1)
                                        #  Go up gently for 1.5s 
    t0 = time.time()
    while time.time() - t0 < 1.5:
        drone.move(up=0.4)            
        time.sleep(0.05)

    # --- Hover for 3s ---
    t0 = time.time()
    while time.time() - t0 < 3.0:
        drone.hover()
        time.sleep(0.1)

    while drone.state.fly_mask:
        drone.land()
        time.sleep(0.1)

if __name__ == "__main__":
    main()
