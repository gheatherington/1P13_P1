import sys

from time import sleep


sys.path.append("../")  # must come before importing Common so Python can find it

from Common.qarm_interface_wrapper import *

from main import *


GRIPPER_IMPLEMENTATION = 1
arm = QArmInterface(GRIPPER_IMPLEMENTATION)

scan_barcode = BarcodeScanner.scan_barcode


def pickup_object(position, angle):
    arm.rotate_gripper(-FULL_GRIPPER_RANGE)
    arm.set_arm_position(position)
    sleep(1)
    arm.rotate_gripper(angle)
    sleep(1)

    arm.rotate_elbow(-20)
    arm.set_arm_position(STORAGE_POS)
    arm.rotate_gripper(-FULL_GRIPPER_RANGE)
    arm.home()


def pos():
    return arm.get_arm_position()  # also prints the position


def go(coords):
    arm.set_arm_position(coords)


def parse_numbers(text):
    """Turn '0.5, 0.2, 0.1' or '[0.5,0.2,0.1]' or '30' into a list of floats."""
    text = text.replace("[", " ").replace("]", " ").replace(",", " ")
    return [float(x) for x in text.split()]


HELP = "(ba/sh/el/wr/gr <deg>, go x,y,z, pos, home, q): "


def main():
    try:
        while True:
            inp = input(HELP).lower().strip()
            cmd = inp[0:2]
            args = inp[2:]

            try:
                if inp == "":
                    continue
                elif inp == "pos":
                    print(pos())
                elif inp == "home":
                    arm.home()
                elif inp == "homego":
                    p = pos()
                    arm.home()
                    go(p)
                elif inp in ("q", "quit", "exit"):
                    break
                elif cmd == "ba":
                    arm.rotate_base(parse_numbers(args)[0])
                elif cmd == "sh":
                    arm.rotate_shoulder(parse_numbers(args)[0])
                elif cmd == "el":
                    arm.rotate_elbow(parse_numbers(args)[0])
                elif cmd == "wr":
                    arm.rotate_wrist(parse_numbers(args)[0])
                elif cmd == "gr":
                    arm.rotate_gripper(parse_numbers(args)[0])
                elif cmd == "go":
                    coords = parse_numbers(args)
                    if len(coords) != 3:
                        print("go needs exactly 3 numbers: go x, y, z")
                    else:
                        go(coords)
                elif inp in OBJECTS:
                    print("Running pickup for " + inp)
                    pickup_object(*OBJECTS[inp])
                else:
                    print("Unknown command.")
            except (ValueError, IndexError):
                print(
                    "Couldn't read the number(s). Example: el -20  or  go 0.5, 0.2, 0.1"
                )
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        arm.home()
