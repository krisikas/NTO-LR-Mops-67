"""Read one simulated camera frame through Clover2."""

import argparse

from clover2 import Clover2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("camera", nargs="?", default="front_camera",
                        choices=("main_camera", "front_camera"))
    args = parser.parse_args()

    drone = Clover2("nto_check_camera")
    camera = drone.camera(args.camera)
    if camera is None:
        parser.exit(1, f"Не удалось создать подписку для {args.camera}\n")

    frame = camera.get_image_msg(timeout=10.0)
    print(f"{args.camera}: {frame.width}×{frame.height}, "
          f"{frame.encoding}, TF: {frame.header.frame_id}")


if __name__ == "__main__":
    main()
