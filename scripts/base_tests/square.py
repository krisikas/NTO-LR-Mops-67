from time import sleep

from clover2 import Clover2

map_size = 13.6
safe_gap = 1.5
H = 2.3

def main():
    drone = Clover2("nto_square")

    drone.navigate_wait("base_link", z=1.5, speed=0.4)
    drone.navigate_wait(frame_id="map", x=map_size, y=0, z=H, speed=1.0, yaw=0.0)
    drone.navigate_wait(frame_id="map", x=map_size, y=map_size - safe_gap, z=H, speed=1.0, yaw=0.0)
    drone.navigate_wait(frame_id="map", x=0, y=map_size, z=H, speed=1.0, yaw=0.0)
    drone.navigate_wait(frame_id="map", x=0, y=0, z=H, speed=1.0, yaw=0.0)

    drone.land()

if __name__ == "__main__":
    main()
