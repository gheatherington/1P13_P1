import fcntl
import os
import struct
import sys


sys.path.append("../")  # must come before importing Common so Python can find it

from time import sleep

from Common.qarm_interface_wrapper import *


GRIPPER_IMPLEMENTATION = 1
arm = QArmInterface(GRIPPER_IMPLEMENTATION)
import main as main_module


# main.py only creates its arm when it is run directly, so when it's imported
# here its functions (like pickup_object) have no arm. Give them this one.
main_module.arm = arm
OBJECTS = main_module.OBJECTS
STORAGE_POS = main_module.STORAGE_POS
FULL_GRIPPER_RANGE = main_module.FULL_GRIPPER_RANGE
pickup_object = main_module.pickup_object

# HOLD_POWER = 0.15  # fraction of full power; tune it (0.1 to 0.25)
#
#
# def pickup_object(position, angle):
#     arm.rotate_gripper(-FULL_GRIPPER_RANGE)
#     arm.home()
#     arm.set_arm_position(position)
#     sleep(1)
#     arm.rotate_gripper(angle)
#     arm.gripper_actuator.gripper_motor.backward(HOLD_POWER)  # keep squeezing
#     sleep(1)
#
#     arm.rotate_shoulder(-20)
#     arm.home()
#     arm.set_arm_position(STORAGE_POS)
#
#     arm.gripper_actuator.gripper_motor.stop()  # Stop holding
#     arm.rotate_gripper(-FULL_GRIPPER_RANGE)
#     arm.home()


# --- Reading the barcode scanner directly ------------------------------------
# The scanner is a USB keyboard, so its keystrokes go to whatever window has
# focus on the Pi's desktop, never to an SSH session. These functions read the
# scanner's raw key events from /dev/input instead, so scanning works from any
# terminal. Set BARCODE_DEVICE=/dev/input/eventN to pick the device by hand.

# struct input_event: time (2 longs), type, code, value
_EVENT_FORMAT = "llHHi"
_EVENT_SIZE = struct.calcsize(_EVENT_FORMAT)
_EV_KEY = 1
_EVIOCGRAB = 0x40044590  # take the device so scans don't also type on the desktop

# Linux key code -> (normal character, shifted character)
_KEYMAP = {
    2: ("1", "!"),
    3: ("2", "@"),
    4: ("3", "#"),
    5: ("4", "$"),
    6: ("5", "%"),
    7: ("6", "^"),
    8: ("7", "&"),
    9: ("8", "*"),
    10: ("9", "("),
    11: ("0", ")"),
    12: ("-", "_"),
    13: ("=", "+"),
    16: ("q", "Q"),
    17: ("w", "W"),
    18: ("e", "E"),
    19: ("r", "R"),
    20: ("t", "T"),
    21: ("y", "Y"),
    22: ("u", "U"),
    23: ("i", "I"),
    24: ("o", "O"),
    25: ("p", "P"),
    26: ("[", "{"),
    27: ("]", "}"),
    30: ("a", "A"),
    31: ("s", "S"),
    32: ("d", "D"),
    33: ("f", "F"),
    34: ("g", "G"),
    35: ("h", "H"),
    36: ("j", "J"),
    37: ("k", "K"),
    38: ("l", "L"),
    39: (";", ":"),
    40: ("'", '"'),
    41: ("`", "~"),
    43: ("\\", "|"),
    44: ("z", "Z"),
    45: ("x", "X"),
    46: ("c", "C"),
    47: ("v", "V"),
    48: ("b", "B"),
    49: ("n", "N"),
    50: ("m", "M"),
    51: (",", "<"),
    52: (".", ">"),
    53: ("/", "?"),
    57: (" ", " "),
    71: ("7", "7"),
    72: ("8", "8"),
    73: ("9", "9"),
    75: ("4", "4"),
    76: ("5", "5"),
    77: ("6", "6"),
    79: ("1", "1"),
    80: ("2", "2"),
    81: ("3", "3"),
    82: ("0", "0"),
    83: (".", "."),
}
_SHIFT_KEYS = (42, 54)
_ENTER_KEYS = (28, 96)


def find_scanner():
    """Return the /dev/input/eventN path of the barcode scanner, or None."""
    if os.environ.get("BARCODE_DEVICE"):
        return os.environ["BARCODE_DEVICE"]
    try:
        with open("/proc/bus/input/devices") as f:
            blocks = f.read().split("\n\n")
    except OSError:
        return None  # not Linux (e.g. the simulator on a Mac)

    keyboards = []
    for block in blocks:
        name = ""
        event = None
        for line in block.splitlines():
            if line.startswith("N: Name="):
                name = line.split("=", 1)[1].strip('"')
            elif line.startswith("H: Handlers=") and "kbd" in line:
                for handler in line.split("=", 1)[1].split():
                    if handler.startswith("event"):
                        event = "/dev/input/" + handler
        if event:
            keyboards.append((name, event))

    # Prefer anything that looks like the scanner, otherwise the first keyboard
    for name, event in keyboards:
        lowered = name.lower()
        if "barcode" in lowered or "scanner" in lowered or "gdmicro" in lowered:
            return event
    for name, event in keyboards:
        if "keyboard" in name.lower():
            return event
    return None


def scan_barcode_direct():
    """Read one barcode straight from the scanner, even over SSH.

    Falls back to input() when no scanner device can be found or opened.
    """
    device = find_scanner()
    if device is None:
        return input("No scanner found, type the barcode: ")
    try:
        fd = os.open(device, os.O_RDONLY)
    except PermissionError:
        print(
            "No permission for "
            + device
            + " (run: sudo usermod -aG input $USER, then log in again)"
        )
        return input("Type the barcode: ")

    print("Scan the barcode now... (reading " + device + ")")
    try:
        try:
            fcntl.ioctl(fd, _EVIOCGRAB, 1)
        except OSError:
            pass  # still works, the scan just also types on the desktop

        text = ""
        shift = False
        while True:
            data = os.read(fd, _EVENT_SIZE)
            if len(data) < _EVENT_SIZE:
                continue
            _, _, ev_type, code, value = struct.unpack(_EVENT_FORMAT, data)
            if ev_type != _EV_KEY:
                continue
            if code in _SHIFT_KEYS:
                shift = value != 0  # held while pressed or repeating
            elif value == 1:  # key pressed
                if code in _ENTER_KEYS:
                    if text:
                        print(text)
                        return text
                elif code in _KEYMAP:
                    text += _KEYMAP[code][1 if shift else 0]
    finally:
        try:
            fcntl.ioctl(fd, _EVIOCGRAB, 0)
        except OSError:
            pass
        os.close(fd)


scan_barcode = scan_barcode_direct
# main.py only sets scan_barcode when run directly, so give its functions this one
main_module.scan_barcode = scan_barcode


def pos():
    return arm.get_arm_position()  # also prints the position


def go(coords):
    arm.set_arm_position(coords)


def parse_numbers(text):
    """Turn '0.5, 0.2, 0.1' or '[0.5,0.2,0.1]' or '30' into a list of floats."""
    text = text.replace("[", " ").replace("]", " ").replace(",", " ")
    return [float(x) for x in text.split()]


HELP = "(ba/sh/el/wr/gr <deg>, go x,y,z, pos, home, scan, q): "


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
                elif inp == "scan":
                    barcode = scan_barcode()
                    print("Scanned: " + repr(barcode))
                    for obj in [i.lower().strip() for i in barcode.split()]:
                        if obj not in OBJECTS:
                            print(f"{obj} doesnt exist")
                            continue
                        pickup_object(*OBJECTS[obj])
                elif inp == "storage":
                    go(STORAGE_POS)
                    arm.rotate_gripper(-FULL_GRIPPER_RANGE)
                    arm.home()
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


if __name__ == "__main__":
    main()
