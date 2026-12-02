"""Взлёт, зависание и посадка в симуляторе Gazebo."""

from time import sleep

from clover2 import Clover2


def main():
    drone = Clover2("nto_takeoff")
    try:
        if not drone.navigate_wait("base_link", z=1.5, speed=0.4):
            raise RuntimeError("Дрон не достиг заданной высоты")
        print("Высота достигнута. Посадка через 10 секунд.", flush=True)
        sleep(10)
    finally:
        if not drone.land():
            raise RuntimeError("Clover2 не подтвердил команду посадки")


if __name__ == "__main__":
    main()
