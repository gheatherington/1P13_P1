# !/usr/bin/env python3
# coding: utf-8

"""Library to make using the Quanser QArm more user-friendly. Exposes low-level
    methods in an easy to use and understandable package/wrapper. Used as as
    part of the P1 project in ENGINEER 1P13 at McMaster University. Contains
    functions to control various joints on the arm in addition to controlling
    an auxiliary gripper motor to facilitate the the creation of gripper
    designs made by students as part of the project. Also contains limits on
    accessible angles to ensure robustness.

Inputs:
    None

Outputs:
    None

Shyavan Sridhar, 2025
"""

# Imports
from Common.unified_qarm_lib import *
from math import radians


class QArmInterface:
    """QArm interface class to act as a wrapper for low-level functions found
    in unified_qarm_lib.py. Contains functions for initialization, homing,
    moving joints, moving the arm to specific coordinates, controlling the
    gripper, etc.
    """

    # Limits and Constants
    BASE_LIM = 170
    SHOULDER_LIM = 85
    ELBOW_UPPER_LIM = 75
    ELBOW_LOWER_LIM = -95
    WRIST_LIM = 160
    LIM_LIST = [BASE_LIM, SHOULDER_LIM, [ELBOW_LOWER_LIM, ELBOW_UPPER_LIM], WRIST_LIM]

    def __init__(self, gripper_implementation) -> None:
        """Initialization for QArm. Creates instances of all required helper
        classes and homes the arm.

        Args:
            self
            gripper_implementation (int):   An identifier for which gripper implementation is being used. 0 is stock
                                            1 is the platform for student designs, 2 is the alternative gripper developed
                                            with parallel linkages rather than cables.

        Returns:
            None
        """

        self.gripper_implementation = gripper_implementation

        self.q_arm = QArm()
        self.utilities = QArmUtilities(self.gripper_implementation)
        self.gripper_actuator = Actuators()

        self.set_led_colour([1, 0, 0])  # Red LED indicates disconnected status
        self.home()
        self.set_led_colour(
            [0, 1, 0]
        )  # Green LED indicates connected and operational status

    def home(self):
        """This function is a pre-defined macro to send the arm to a "home"
        position with all joint angles set to 0.

        Args:
            self

        Returns:
            None
        """

        self.q_arm.return_home()

    def set_led_colour(self, colour: list[float]) -> None:
        """This function sets the base LED ring colour. Used as a status LED
        for debugging in this case. Takes colour as RGB values.

        Args:
            self
            baseLED (list[float]): Base RGB LED state as a list.

        Returns:
            None
        """

        self.q_arm.write_LEDs(np.array(colour, dtype=np.float64))

    def rotate_base(self, angle: float) -> None:
        """This function is a wrapper to rotate the base joint of the QArm alone.
        angle is provided in degrees and is an increment to adjust the
        current value by. It is relative, not absolute.

        Args:
            self
            angle (float): Base angle increment in degrees.

        Returns:
            None
        """

        self.q_arm.read_std()

        b, s, e, w, g = self.q_arm.measJointPosition
        b += radians(angle)  # Increment base angle

        # Check if new angle is invalid or produces a position outside of reach
        if abs(b) > radians(self.BASE_LIM):
            print("Invalid angle, base can only rotate ±170°.")
            return
        elif not self.utilities.within_reach(
            self.utilities.qarm_forward_kinematics(
                np.array([b, s, e, w], dtype=np.float64)
            )[0]
        ):
            print("Invalid angle, outside of QArm reach.")
            return

        # Write base angle
        self.q_arm.write_other_buffer[0:4] = np.array([b, s, e, w], dtype=np.float64)
        self.q_arm.write_other_buffer[4] = g

        self.q_arm.write_all_arm_joints()

    def rotate_shoulder(self, angle: float) -> None:
        """This function is a wrapper to rotate the shoulder joint of the QArm alone.
        angle is provided in degrees and is an increment to adjust the
        current value by. It is relative, not absolute.

        Args:
            self
            angle (float): Shoulder angle increment in degrees.

        Returns:
            None
        """

        self.q_arm.read_std()

        b, s, e, w, g = self.q_arm.measJointPosition
        s += radians(angle)  # Increment shoulder angle

        # Check if new angle is invalid or produces a position outside of reach
        if abs(s) > radians(self.SHOULDER_LIM):
            print("Invalid angle, shoulder can only rotate ±85°.")
            return
        elif not self.utilities.within_reach(
            self.utilities.qarm_forward_kinematics(
                np.array([b, s, e, w], dtype=np.float64)
            )[0]
        ):
            print("Invalid angle, outside of QArm reach.")
            return

        # Write shoulder angle
        self.q_arm.write_other_buffer[0:4] = np.array([b, s, e, w], dtype=np.float64)
        self.q_arm.write_other_buffer[4] = g

        self.q_arm.write_all_arm_joints()

    def rotate_elbow(self, angle) -> None:
        """This function is a wrapper to rotate the elbow joint of the QArm alone.
        angle is provided in degrees and is an increment to adjust the
        current value by. It is relative, not absolute.

        Args:
            self
            angle (float): Elbow angle increment in degrees.

        Returns:
            None
        """

        self.q_arm.read_std()

        b, s, e, w, g = self.q_arm.measJointPosition
        e += radians(angle)  # Increment elbow angle

        # Check if new angle is invalid or produces a position outside of reach
        if e < radians(self.ELBOW_LOWER_LIM) or e > radians(self.ELBOW_UPPER_LIM):
            print("Invalid angle, elbow can only rotate between -95° and +75°.")
            return
        elif not self.utilities.within_reach(
            self.utilities.qarm_forward_kinematics(
                np.array([b, s, e, w], dtype=np.float64)
            )[0]
        ):
            print("Invalid angle, outside of QArm reach.")
            return

        # Write elbow angle
        self.q_arm.write_other_buffer[0:4] = np.array([b, s, e, w], dtype=np.float64)
        self.q_arm.write_other_buffer[4] = g

        self.q_arm.write_all_arm_joints()

    def rotate_wrist(self, angle) -> None:
        """This function is a wrapper to rotate the wrist joint of the QArm alone.
        angle is provided in degrees and is an increment to adjust the
        current value by. It is relative, not absolute.

        Args:
            self
            angle (float): Wrist angle increment in degrees.

        Returns:
            None
        """

        self.q_arm.read_std()

        b, s, e, w, g = self.q_arm.measJointPosition
        w += radians(angle)  # Increment wrist angle

        # Check if new angle is invalid or produces a position outside of reach
        if abs(w) > radians(self.WRIST_LIM):
            print("Invalid angle, wrist can only rotate ±160°.")
            return
        elif not self.utilities.within_reach(
            self.utilities.qarm_forward_kinematics(
                np.array([b, s, e, w], dtype=np.float64)
            )[0]
        ):
            print("Invalid angle, outside of QArm reach.")
            return

        # Write wrist angle
        self.q_arm.write_other_buffer[0:4] = np.array([b, s, e, w], dtype=np.float64)
        self.q_arm.write_other_buffer[4] = g

        self.q_arm.write_all_arm_joints()

    def rotate_gripper(self, angle) -> None:
        """This function is a wrapper to rotate the gripper joint of the QArm alone.
        angle is provided in degrees and is an increment to adjust the
        current value by. It is relative, not absolute.

        Args:
            self
            angle (float): Gripper angle increment in degrees.

        Returns:
            None
        """

        # Determine gripper implementation to know which gripper motor to write to
        if self.gripper_implementation == 1:
            # Given gripper implementation 1, use pre-defined gripper motor macros from unified_qarm_lib.py
            if angle < 0:
                self.gripper_actuator.move_gripper_motor_deg("cc", abs(angle))
            else:
                self.gripper_actuator.move_gripper_motor_deg("c", angle)
        else:
            self.q_arm.read_std()

            b, s, e, w, g = self.q_arm.measJointPosition
            g += angle / 90 * 0.8 + 0.1  # Increment wrist angle

            # Check if new angle is invalid
            if g > 0.9 or g < 0.1:
                print("Invalid angle, wrist can only rotate ±45°.")
                return

            # Write gripper angle
            self.q_arm.write_other_buffer[0:4] = np.array(
                [b, s, e, w], dtype=np.float64
            )
            self.q_arm.write_other_buffer[4] = g

            self.q_arm.write_all_arm_joints()

    def get_arm_position(self) -> list[float]:
        """This function obtains the current position of the QArm in cartesian
        coordinates with units of metres using the forward kinematics
        computations outlined in unified_qarm_lib.py.

        Args:
            self

        Returns:
            position (list[float]): The current X, Y, Z coordinate as a list.
        """

        self.q_arm.read_std()

        b, s, e, w, g = self.q_arm.measJointPosition  # Get current joint angles
        position = self.utilities.qarm_forward_kinematics(
            np.array([b, s, e, w], dtype=np.float64)
        )[
            0
        ]  # Perform forward kinematics computations to convert to cartesian coordinates

        position_str = [str(i) for i in position]
        print(
            f"Position (X, Y, Z): ({', '.join(position_str)})"
        )  # Print for easy viewing

        return position.tolist()  # Return as list if desired for use in program

    def set_arm_position(self, position: list[float]) -> None:
        """This function moves the QArm to a specific cartesian coordinate
        with units of metres using the inverse kinematics computations
        outlined in unified_qarm_lib.py.

        Args:
            self
            position (list[float]): The desired X, Y, Z coordinate as a list

        Returns:
            None
        """

        self.q_arm.read_std()

        b, s, e, w, g = self.q_arm.measJointPosition  # Get current joint angles
        p = np.array(position, dtype=np.float64)

        # Check if position is within reach of arm using positions mesh, only proceed with computations if this is the case.
        if not self.utilities.within_reach(p):
            print("Invalid position, outside of QArm reach.")
            return

        phi_possible = self.utilities.qarm_inverse_kinematics(
            p, w, np.array([b, s, e, w], dtype=np.float64)
        )  # Perform inverse kinematics computations to convert cartesian coordinate input to possible angles
        phi_chosen_index = 0

        # Loop through phi_optimal and confirm if any angles are not physically possible by checking them against joint limits
        # Ideally we'd use phi_optimal for our movement command since it is the shortest physical path between the current position and the new one.
        for i in range(4):
            if i == 2:
                if phi_possible[1][i] < radians(self.LIM_LIST[2][0]) or phi_possible[1][
                    i
                ] > radians(self.LIM_LIST[2][1]):
                    phi_chosen_index += 1
                    break
            else:
                if abs(phi_possible[1][i]) > radians(self.LIM_LIST[i]):
                    phi_chosen_index += 1
                    break

        # If phi_optimal is is not physically possible, loop through all 4 inverse kinematics solutions and find one that is.
        if phi_chosen_index != 0:
            for i in np.transpose(phi_possible[0]):
                current_phi_chosen_index = phi_chosen_index

                for j in range(4):
                    if j == 2:
                        if i[j] < radians(self.LIM_LIST[2][0]) or i[j] > radians(
                            self.LIM_LIST[2][1]
                        ):
                            phi_chosen_index += 1
                            break
                    else:
                        if abs(i[j]) > radians(self.LIM_LIST[j]):
                            phi_chosen_index += 1
                            break

                # If a workable solution is found, break and do it
                if current_phi_chosen_index == phi_chosen_index:
                    break

        # Set phi to be the chosen soution that is physically possible and relatively optimal
        if phi_chosen_index == 0:
            phi = phi_possible[1]
        else:
            phi = np.transpose(phi_possible[0])[phi_chosen_index - 1]

        # Write joint angles and move arm
        self.q_arm.write_other_buffer[0:4] = phi
        self.q_arm.write_other_buffer[4] = g

        self.q_arm.write_all_arm_joints()

    def end_arm_connection(self) -> None:
        """This function terminates communications with the QArm to clean
        things up after a script is run, making it ready for the next run.
        Runs termination macro from unified_qarm_lib.py.

        Args:
            self

        Returns:
            None
        """

        self.q_arm.terminate()


class BarcodeScanner:
    """Barcode scanner interface class. This class contains a method to scan a
    barcode and return the scanned result. Just a wrapper so the students
    don't have to call input. That's it.
    """

    @staticmethod
    def scan_barcode() -> str:
        """This function uses input() to scan a barcode and returns the scanned string.

        Args:
            None

        Returns:
            barcode (str): The scanned string from the barcode.
        """

        # Use input() since barcode scanner shows up as a Human Interface Device (HID) keyboard
        barcode = input("Click inside the shell window and scan the barcode: ")

        return barcode


if __name__ == "__main__":
    print(
        "You should be importing this as a module for your code, not running it directly."
    )
