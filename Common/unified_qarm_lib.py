# !/usr/bin/env python3
# coding: utf-8

"""Library to access low level functions of for the Quanser QArm as part of
    the P1 project in ENGINEER 1P13 at McMaster University. Contains functions
    to perform low-level reads and writes on the arm in addition to controlling
    an auxiliary gripper motor to facilitate the the creation of gripper
    designs made by students as part of the project. Also contains utilities to
    facilitate the computation of inverse and forward kinematics for the arm
    and current limits and timeouts to ensure robustness. Modified from the
    p_QArm.py and q_misc.py files from Quanser's Academic Resources repository.

Inputs:
    None

Outputs:
    None

Shyavan Sridhar, 2025
"""

# Imports
import os
import sys
import trimesh
import numpy as np
import numpy.typing as npt
from time import time

# Hardware backend. On the lab QArm (Linux) the real quanser/gpiozero
# libraries are used. On a laptop without them (macOS/Windows), or when
# QARM_SIM=1 is set, the software simulator in qarm_sim.py is used instead so
# the rest of this file (kinematics, limits, reach mesh) still runs for testing.
_FORCE_SIM = os.environ.get("QARM_SIM", "").strip().lower() in ("1", "true", "yes", "on")
try:
    if _FORCE_SIM:
        raise ImportError("QARM_SIM is set")
    from gpiozero import RotaryEncoder, Motor
    from quanser.hardware import HIL, HILError, PWMMode, MAX_STRING_LENGTH

    SIMULATED = False
except ImportError:
    if sys.platform.startswith("linux") and not _FORCE_SIM:
        raise  # On the lab machine a missing library is a real problem; don't hide it.
    try:
        from Common.qarm_sim import HIL, HILError, PWMMode, MAX_STRING_LENGTH
        from Common.qarm_sim import RotaryEncoder, Motor
    except ImportError:
        from qarm_sim import HIL, HILError, PWMMode, MAX_STRING_LENGTH
        from qarm_sim import RotaryEncoder, Motor

    SIMULATED = True

_COMMON_DIR = os.path.dirname(os.path.abspath(__file__))  # folder holding the reach .stl meshes


class Utilities:
    """Class object consisting of common utilities such as saturation methods.
    Taken from q_misc.py from Quanser's Academic Resources repository
    without modfification.
    """

    @staticmethod
    def saturate(value: float, upper: float, lower: float) -> float:
        """Saturate the input value based on the upper and lower thresholds provided.

        For example,
        >>> saturate(0.1, 0.2, -0.2) # will yield 0.1
        >>> saturate(0.3, 0.2, -0.2) # will yield 0.2
        >>> saturate(-0.3, 0.2, -0.2) # will yield -0.2

        Args:
            value (float):  The input value to be clamped between the upper
                            and lower bounds.
            upper (float):  The upper bound.
            lower (float):  The lower bound.

        Returns:
            value_sat (float): The clamped output.
        """

        value_sat = value

        if value > upper:
            value_sat = upper
        if value < lower:
            value_sat = lower

        return value_sat


saturate = Utilities.saturate


class QArm:
    """QArm class for initialization, I/O and termination. Taken from
    p_QArm.py from Quanser's Academic Resources Repository with extensive
    modification. Contains functions to perform low-level reads and writes to
    the arm in addition to using current limits and timeouts for robustness.
    """

    # Writing Variables
    write_other_channels = np.array(
        [1000, 1001, 1002, 1003, 1004, 11000, 11001, 11002, 11003, 11005, 11006, 11007],
        dtype=np.int32,
    )
    write_other_buffer = np.zeros(12, dtype=np.float64)
    write_LED_channels = np.array([11005, 11006, 11007], dtype=np.int32)
    write_LED_buffer = np.array([1, 0, 0], dtype=np.float64)

    # Reading Variables
    read_other_channels = np.array(
        [
            1000,
            1001,
            1002,
            1003,
            1004,
            3000,
            3001,
            3002,
            3003,
            3004,
            10000,
            10001,
            10002,
            10003,
            10004,
            11000,
            11001,
            11002,
            11003,
            11004,
        ],
        dtype=np.int32,
    )
    read_other_buffer = np.zeros(20, dtype=np.float64)

    # User LEDs Write Only - Other channel 11004:11007 are User LEDs
    read_analog_channels = np.array([5, 6, 7, 8, 9], dtype=np.int32)
    read_analog_buffer = np.zeros(5, dtype=np.float64)

    # Status Output Variables
    measJointCurrent = np.zeros(5, dtype=np.float64)
    measJointPosition = np.zeros(5, dtype=np.float64)
    measJointSpeed = np.zeros(5, dtype=np.float64)
    measJointPWM = np.zeros(5, dtype=np.float64)
    measJointTemperature = np.zeros(5, dtype=np.float64)
    status = False

    # Constants and Limits
    ANGLE_ERROR = 0.03  # 0.03 rad is considered good enough precision to complete a movement on the arm
    CURRENT_LIMITS_INSTANTANEOUS = np.array(
        [4.4, 8.8, 4.4, 2.3, 1.4]
    )  # Current limits taken from Quanser QArm User Manual
    CURRENT_LIMITS_CONTINUOUS = np.array(
        [1.1, 2.2, 1.1, 0.6, 0.35]
    )  # Current limits taken from Quanser QArm User Manual
    JOINTS = [
        "Base",
        "Shoulder",
        "Elbow",
        "Wrist",
        "Gripper",
    ]  # Joint names corresponding to indecies for human readability

    def __init__(self) -> None:
        """Initialization for QArm. Configures the QArm in Position (0) or
        PWM (1) mode based on the input, and returns a handle to the card. Use
        the handle for other read/write method.

        Args:
            self

        Returns:
            None
        """

        self.mode = 0  # Only Position Mode is tested and available in Python
        self.hardware = 1  # Only Hardware support is enabled
        self.card = HIL()

        if self.hardware:
            board_identifier = "0"
        else:
            board_identifier = "0@tcpip://localhost:18900?nagle='off'"

        board_specific_options = f"j0_mode={int(self.mode)};j1_mode={int(self.mode)};j2_mode={int(self.mode)};j3_mode={int(self.mode)};gripper_mode=0;j0_profile_config=0;j0_profile_velocity=1.5708;j0_profile_acceleration=1.0472;j1_profile_config=0;j1_profile_velocity=1.5708;j1_profile_acceleration=1.0472;j2_profile_config=0;j2_profile_velocity=1.5708;j2_profile_acceleration=1.0472;j3_profile_config=0;j3_profile_velocity=1.5708;j3_profile_acceleration=1.0472;"

        try:
            # Open the Card
            self.card.open("qarm_usb", board_identifier)

            if self.card.is_valid():
                self.card.set_card_specific_options(
                    board_specific_options, MAX_STRING_LENGTH
                )

                self.status = True

                if self.mode:
                    print("QArm configured in PWM Mode.")
                else:
                    print("QArm configured in Position Mode.")

        except HILError as h:
            self.write_LEDs(
                np.array([0, 0, 1], dtype=np.float64)
            )  # Blue status LED configured as error state
            print(h.get_error_message())

    def terminate(self) -> None:
        """This function terminates the QArm card after setting final values
        for home position and 0 pwm.

        Args:
            self

        Returns:
            None
        """

        # Other channel 1000 is steering, 11008:11011 are 4x indicators, and 11000:11003 are 4x lamps
        self.write_other_buffer = np.zeros(12, dtype=np.float64)

        try:
            # self.card.write(
            #     None,
            #     0,
            #     None,
            #     0,
            #     None,
            #     0,
            #     self.write_other_channels,
            #     12,
            #     None,
            #     None,
            #     None,
            #     self.write_other_buffer,
            # )  # Comment this out to prevent arm from homing on termination
            self.card.close()
            print("QArm terminated successfully.")

        except HILError as h:
            self.write_LEDs(
                np.array([0, 0, 1], dtype=np.float64)
            )  # Blue status LED configured as error state
            print(h.get_error_message())

    def read_write_std(
        self,
        phiCMD: npt.NDArray[np.float64] = np.zeros(4, dtype=np.float64),
        grpCMD: npt.NDArray[np.float64] = np.zeros(1, dtype=np.float64),
        baseLED: npt.NDArray[np.float64] = np.array([1, 0, 0], dtype=np.float64),
    ) -> None:
        """This function writes motor and LED commands, and read the battery
        voltage, motor current and encoder counts. This is a direct and raw
        write with no protections for robustness. Not recommended unless
        you have a specific use case for it.

        Args:
            self
            phiCMD (NDArray[float64]):  Angular position of joints 1 to 4 as a 4x1 numpy array (active in Position mode only).
            grpCMD (NDArray[float64]):  Gripper position 1x1 numpy array.
            baseLED (NDArray[float64]): Base RGB LED state as a 3x1 numpy array.

        Returns:
            None (use the self variables - measJointCurrent, measJointPosition, measJointSpeed, measJointPWM and measJointTemperature)
        """

        self.write_other_buffer[4] = saturate(grpCMD, 0.9, 0.1)  # type: ignore # Saturate gripper between 0.1 (open) and 0.9 (close)
        self.write_other_buffer[9:12] = baseLED  # Write base LED colour: R, G, B

        if self.mode:
            self.write_other_buffer[5:9] = np.zeros(4, dtype=np.float64)
        else:
            self.write_other_buffer[0:4] = phiCMD

        # IO
        try:
            if True:
                # Writes: Analog Channel, Num Analog Channel, PWM Channel, Num PWM Channel, Digital Channel, Num Digital Channel, Other Channel, Num Other Channel, Analog Buffer, PWM Buffer, Digital Buffer, Other Buffer
                self.card.write(
                    None,
                    0,
                    None,
                    0,
                    None,
                    0,
                    self.write_other_channels,
                    12,
                    None,
                    None,
                    None,
                    self.write_other_buffer,
                )

                # Reads: Analog Channel, Num Analog Channel, PWM Channel, Num PWM Channel, Digital Channel, Num Digital Channel, Other Channel, Num Other Channel, Analog Buffer, PWM Buffer, Digital Buffer, Other Buffer
                self.card.read(
                    self.read_analog_channels,
                    5,
                    None,
                    0,
                    None,
                    0,
                    self.read_other_channels,
                    20,
                    self.read_analog_buffer,
                    None,
                    None,
                    self.read_other_buffer,
                )

                # Update status output variables
                self.measJointCurrent = self.read_analog_buffer
                self.measJointPosition = self.read_other_buffer[0:5]
                self.measJointSpeed = self.read_other_buffer[5:10]
                self.measJointPWM = self.read_other_buffer[15:20]
                self.measJointTemperature = self.read_other_buffer[10:15]

        except HILError as h:
            self.write_LEDs(
                np.array([0, 0, 1], dtype=np.float64)
            )  # Blue status LED configured as error state
            print(h.get_error_message())

        finally:
            pass

    def read_std(self) -> None:
        """This function reads the battery voltage, motor current and encoder
        counts. Useful to read and check status periodically and act on
        certain inputs.

        Args:
            self

        Returns:
            None (use the self variables - measJointCurrent, measJointPosition, measJointSpeed, measJointPWM and measJointTemperature)
        """

        # IO
        try:
            if True:
                # Reads: Analog Channel, Num Analog Channel, PWM Channel, Num PWM Channel, Digital Channel, Num Digital Channel, Other Channel, Num Other Channel, Analog Buffer, PWM Buffer, Digital Buffer, Other Buffer
                self.card.read(
                    self.read_analog_channels,
                    5,
                    None,
                    0,
                    None,
                    0,
                    self.read_other_channels,
                    20,
                    self.read_analog_buffer,
                    None,
                    None,
                    self.read_other_buffer,
                )

                # Update status output variables
                self.measJointCurrent = self.read_analog_buffer
                self.measJointPosition = self.read_other_buffer[0:5]
                self.measJointSpeed = self.read_other_buffer[5:10]
                self.measJointPWM = self.read_other_buffer[15:20]
                self.measJointTemperature = self.read_other_buffer[10:15]

        except HILError as h:
            self.write_LEDs(
                np.array([0, 0, 1], dtype=np.float64)
            )  # Blue status LED configured as error state
            print(h.get_error_message())

        finally:
            pass

    def write_LEDs(
        self, baseLED: npt.NDArray[np.float64] = np.array([1, 0, 0], dtype=np.float64)
    ) -> None:
        """This function writes LED commands (eg. to verify functionality HIL
        Card access). Used as a status LED for debugging in this case.
        Takes colour as RGB values.

        Args:
            self
            baseLED (NDArray[float64]): Base RGB LED state as a 3x1 numpy array.

        Returns:
            None
        """

        self.write_LED_buffer = baseLED  # Set buffer

        # IO
        try:
            if True:
                # Writes: Analog Channel, Num Analog Channel, PWM Channel, Num PWM Channel, Digital Channel, Num Digital Channel, Other Channel, Num Other Channel, Analog Buffer, PWM Buffer, Digital Buffer, Other Buffer
                self.card.write(
                    None,
                    0,
                    None,
                    0,
                    None,
                    0,
                    self.write_LED_channels,
                    3,
                    None,
                    None,
                    None,
                    self.write_LED_buffer,
                )

        except HILError as h:
            print(
                h.get_error_message()
            )  # If displaying LEDs itself causes an HIL error, there's no point trying to show the blue status light...

        finally:
            pass

    def write_all_arm_joints(self) -> None:
        """This function writes all the arm joints with protections such as
        current limits and timeouts. This is recommended for any motions
        the arm needs to make or read_write_std(). Only writes to each
        joint, doesn't write anything else.

        Args:
            self

        Returns:
            None
        """

        try:
            # Write joints alone
            self.card.write(
                None,
                0,
                None,
                0,
                None,
                0,
                self.write_other_channels,
                9,
                None,
                None,
                None,
                self.write_other_buffer,
            )

            self.read_std()  # Read status for feedback & protections

            targets = np.array(self.write_other_buffer[0:5])  # Joint position targets
            positions = np.copy(self.measJointPosition)  # Current positions
            prev_positions = np.copy(positions)  # Previous positions
            currents = np.copy(self.measJointCurrent)  # Current readings

            errors = np.abs(targets - positions)  # Error in positions
            currents_overload = (
                np.abs(currents) > self.CURRENT_LIMITS_INSTANTANEOUS
            )  # Array of overloaded joints
            currents_high = (
                np.abs(currents) > self.CURRENT_LIMITS_CONTINUOUS
            )  # Array of joints with high current draw
            stuck_joints = np.logical_and(
                np.abs(positions - prev_positions) < self.ANGLE_ERROR,
                errors > self.ANGLE_ERROR,
            )  # Array of stuck joints

            current_overload = False  # Overload flag
            current_high = False  # High current flag
            stuck = False  # Stuck flag

            time_current_overload = None  # Start time of overload condition
            time_current_high = None  # Start time of high current condition
            time_stuck = None  # Start time of stuck condition

            # Loop until all joints have completed their movements
            while np.any(errors > self.ANGLE_ERROR):
                # Read and update all variables
                self.read_std()

                prev_positions = np.copy(positions)
                positions = np.copy(self.measJointPosition)
                currents = np.copy(self.measJointCurrent)

                errors = np.abs(targets - positions)
                currents_overload = np.abs(currents) > self.CURRENT_LIMITS_INSTANTANEOUS
                currents_high = np.abs(currents) > self.CURRENT_LIMITS_CONTINUOUS
                stuck_joints = np.logical_and(
                    np.abs(positions - prev_positions) < self.ANGLE_ERROR,
                    errors > self.ANGLE_ERROR,
                )

                if np.any(currents_overload) and not current_overload:
                    # Start counting time elapsed for overload condition and raise flag
                    time_current_overload = time()
                    current_overload = True
                elif np.any(currents_high) and not current_high:
                    # Start counting time elapsed for high current condition and raise flag
                    time_current_high = time()
                    current_high = True
                elif not (np.any(currents_overload) or np.any(currents_high)) and (
                    current_overload or current_high
                ):
                    # Reset times and flags for conditions if they have subsided within the timeout period
                    current_overload = False
                    current_high = False
                    time_current_overload = None
                    time_current_high = None

                if current_overload and time_current_overload != None:
                    if time() - time_current_overload > 0.1:
                        # If it's over 100 ms of overload condition from when
                        # counting started, stop arm by overwriting position
                        # and let the user know.
                        targets = np.copy(positions)
                        self.write_other_buffer[0:5] = targets

                        self.card.write(
                            None,
                            0,
                            None,
                            0,
                            None,
                            0,
                            self.write_other_channels,
                            9,
                            None,
                            None,
                            None,
                            self.write_other_buffer,
                        )
                        self.write_LEDs(
                            np.array([0, 0, 1], dtype=np.float64)
                        )  # Blue status LED configured as error state

                        joint_indecies_overload = np.where(currents_overload)[0]
                        joint_overload = [
                            self.JOINTS[i] for i in joint_indecies_overload
                        ]

                        print(
                            f"Exceeded instantaneous current limit on joints: {joint_overload}."
                        )  # List overloaded joints
                        break
                elif current_high and time_current_high != None:
                    if time() - time_current_high > 30:
                        # If it's over 30 s of high current condition from when
                        # counting started, stop arm by overwriting position
                        # and let the user know.
                        targets = np.copy(positions)
                        self.write_other_buffer[0:5] = targets

                        self.card.write(
                            None,
                            0,
                            None,
                            0,
                            None,
                            0,
                            self.write_other_channels,
                            9,
                            None,
                            None,
                            None,
                            self.write_other_buffer,
                        )
                        self.write_LEDs(
                            np.array([0, 0, 1], dtype=np.float64)
                        )  # Blue status LED configured as error state

                        joint_indecies_high = np.where(currents_high)[0]
                        joint_high = [self.JOINTS[i] for i in joint_indecies_high]

                        print(
                            f"Exceeded continuous current limit on joints: {joint_high}."
                        )  # List joints with high current
                        break

                if np.any(stuck_joints) and not stuck:
                    # Start counting time elapsed for stuck condition and raise flag
                    time_stuck = time()
                    stuck = True
                elif not np.any(stuck_joints) and stuck:
                    # Reset times and flags for conditions if they have subsided within the timeout period
                    stuck = False
                    time_stuck = None

                if stuck and time_stuck != None:
                    if time() - time_stuck > 5:
                        # If it's over 5 s of stuck condition from when
                        # counting started, stop arm by overwriting position
                        # and let the user know.
                        targets = np.copy(positions)
                        self.write_other_buffer[0:5] = targets

                        self.card.write(
                            None,
                            0,
                            None,
                            0,
                            None,
                            0,
                            self.write_other_channels,
                            9,
                            None,
                            None,
                            None,
                            self.write_other_buffer,
                        )
                        self.write_LEDs(
                            np.array([0, 0, 1], dtype=np.float64)
                        )  # Blue status LED configured as error state

                        joint_indecies_stuck = np.where(stuck_joints)[0]
                        joint_stuck = [self.JOINTS[i] for i in joint_indecies_stuck]

                        print(
                            f"Stuck moving on joints: {joint_stuck}."
                        )  # List stuck joints
                        break

        except HILError as h:
            self.write_LEDs(
                np.array([0, 0, 1], dtype=np.float64)
            )  # Blue status LED configured as error state
            print(h.get_error_message())

        finally:
            pass

    def return_home(self) -> None:
        """This function is a pre-defined macro to send the arm to a "home"
        position with all joint angles set to 0.

        Args:
            self

        Returns:
            None
        """

        self.write_other_buffer[0:4] = np.array([0, 0, 0, 0], dtype=np.float64)
        self.write_other_buffer[4] = 0.1

        self.write_all_arm_joints()


class QArmUtilities:
    """QArm utilities, such as Forward/Inverse Kinematics, Differential
    Kinematics, etc. Also has functions to check if a position is possible
    for the arm to get to based on a mesh of possible positions.
    """

    # QArm Physical Constants
    L1 = 0.1400  # Height of Base
    L2 = 0.3500  # Length of Humerus
    L3 = 0.0500  # Length of Elbow
    L4 = 0.2500  # Length of Forearm

    beta = np.arctan(L3 / L2)

    lambda1 = L1
    lambda2 = np.sqrt(L2**2 + L3**2)

    def __init__(self, gripper_implementation: int) -> None:
        """Initialization subroutine for the QArm Utilities. Requires setup
        based on gripper implementation which will affect inverse
        kinematics. L5 is the length of the gripper imlpementation in
        question and armReach is the mesh of possible positions based on
        the anatomy of the arm Produced through Autodesk Inventor.

        Args:
            self
            gripper_implementation (int):   An identifier for which gripper implementation is being used. 0 is stock
                                            1 is the platform for student designs, 2 is the alternative gripper developed
                                            with parallel linkages rather than cables.

        Returns:
            None
        """

        if gripper_implementation == 0:
            self.L5 = 0.150
            self.armReach = trimesh.load_mesh(os.path.join(_COMMON_DIR, "QArmReachStock.stl"))
        elif gripper_implementation == 1:
            self.L5 = 0.1239
            self.armReach = trimesh.load_mesh(os.path.join(_COMMON_DIR, "QArmReachPlatform.stl"))
        elif gripper_implementation == 2:
            self.L5 = 0.19635
            self.armReach = trimesh.load_mesh(os.path.join(_COMMON_DIR, "QArmReachAlternate.stl"))
        else:
            raise Exception(
                "Invalid gripper implementation. Please enter either 0, 1, or 2."
            )

        self.lambda3 = self.L4 + self.L5

        self.armReach.apply_scale(0.001)  # Scale mesh units (mm) to QArm units (m).

    @staticmethod
    def take_user_input_joint_space() -> npt.NDArray[np.float64]:
        """This method takes user input for joint commands. Note that this
        method pauses execution until it returns. This is elegantly useful
        with the Position Mode on the QArm, which uses low level
        trajectory generation.

        Args:
            None

        Returns:
            result (NDArray[float64]): The output 5 joint angles entered by the user.
        """

        stringCmd = input(
            "Where should the arm go? Enter floating point values separated by commas for the base, shoulder, elbow, wrist, and gripper.\nAll joints are floats, gripper is boolean. Type Ctrl+C to exit)\n"
        )

        try:
            stringCmd = stringCmd.split(",")
            result = np.array([float(stringCmd[i]) for i in range(len(stringCmd))])
        except:
            print("Invalid entry. Going HOME instead. Please try again.")

            result = np.array([0, 0, 0, 0, 0])
        finally:
            return result

    @staticmethod
    def take_user_input_task_space() -> npt.NDArray[np.float64]:
        """This method takes user input for end-effector position commands.
        Note that this method pauses execution until it returns. Note
        that this uses joint level trajectory generation, so the
        end-effector path will not be linear.

        Args:
            None

        Returns:
            result (NDArray[float64]): The output cartesian coordinates and gripper value entered by the user.
        """

        stringCmd = input(
            "Where should the end-effector go? Enter floating point values separated by commas for the X, Y, Z, and gripper.\nAll values are floats, gripper is boolean. Type Ctrl+C to exit)\n"
        )

        try:
            stringCmd = stringCmd.split(",")
            result = np.array([float(stringCmd[i]) for i in range(len(stringCmd))])
        except:
            print("Invalid entry. Going HOME instead. Please try again.")

            result = np.array([0.45, 0.00, 0.49, 0])
        finally:
            return result

    def qarm_forward_kinematics(
        self, phi: npt.NDArray[np.float64]
    ) -> tuple[npt.NDArray[np.float64], npt.NDArray[np.float64]]:
        """QUANSER_ARM_FPK v 1.0 - 30th August 2020
        This method calculates the forward kinematics for the QArm. Given
        the angles for each joint, it produces a cartesian coordinate.

        Reference:
            Chapter 3. Forward Kinematics
            Robot Dynamics and Control, Spong, Vidyasagar, 1989

        Args:
            self
            phi (NDArray[float64]):  Alternate joint angles vector 4 x 1

        Returns:
            p4 (NDArray[float64]):   End-effector frame {4} position vector expressed in base frame {0}
            R04 (NDArray[float64]):  rotation matrix from end-effector frame {4} to base frame {0}
        """

        # From phi space to theta space
        theta = phi
        theta[0] = phi[0]
        theta[1] = phi[1] + self.beta - np.pi / 2
        theta[2] = phi[2] - self.beta
        theta[3] = phi[3]

        # Transformation matrices for all frames:

        # T{i-1}{i} = quanser_arm_DH(  a, alpha,  d,     theta )
        T01 = self.quanser_arm_DH(0, -np.pi / 2, self.lambda1, theta[0])
        T12 = self.quanser_arm_DH(self.lambda2, 0, 0, theta[1])
        T23 = self.quanser_arm_DH(0, -np.pi / 2, 0, theta[2])
        T34 = self.quanser_arm_DH(0, 0, self.lambda3, theta[3])

        T02 = T01 @ T12
        T03 = T02 @ T23
        T04 = T03 @ T34

        # Position of end-effector Transformation

        # Extract the Position vector
        # p1   = T01(1:3,4);
        # p2   = T02(1:3,4);
        # p3   = T03(1:3,4);
        p4 = T04[0:3, 3]

        # Extract the Rotation matrix
        # R01 = T01(1:3,1:3);
        # R02 = T02(1:3,1:3);
        # R03 = T03(1:3,1:3);
        R04 = T04[0:3, 0:3]

        return p4, R04

    def qarm_inverse_kinematics(
        self,
        p: npt.NDArray[np.float64],
        gamma: float,
        phi_prev: npt.NDArray[np.float64],
    ) -> tuple[npt.NDArray[np.float64], npt.NDArray[np.float64]]:
        """QUANSER_ARM_IPK v 1.0 - 31st August 2020
        This method calculates the inverse kinematics for the QArm. Given a
        cartesian coordinate, it produces a series of 4 joint angle solutions.

        Reference:
            Chapter 4. Inverse Kinematics
            Robot Dynamics and Control, Spong, Vidyasagar, 1989

        Args:
            self
            p (NDArray[float64]):           end-effector position vector expressed in base frame {0}
            gamma (float):                  wrist rotation angle gamma

        Returns:
            phi_optimal (NDArray[float64]): Best solution depending on phi_prev
            phi (NDArray[float64]):         All four Inverse Kinematics solutions as a 4x4 matrix. Each col is a solution.
        """

        # Initialization
        theta = np.zeros((4, 4), dtype=np.float64)
        phi = np.zeros((4, 4), dtype=np.float64)

        # Equations:
        # lambda2 cos(theta2) + (-lambda3) sin(theta2 + theta3) = sqrt(x^2 + y^2)
        #   A     cos( 2    ) +     C      sin(   2   +    3  ) =    D

        # lambda2 sin(theta2) - (-lambda3) cos(theta2 + theta3) = lambda1 - z
        #   A     sin( 2    ) -     C      cos(   2   +    3  ) =    H

        # Solution:
        def inv_kin_setup(p):
            A = self.lambda2
            C = -self.lambda3
            H = self.lambda1 - p[2]
            D1 = -np.sqrt(p[0] ** 2 + p[1] ** 2)
            D2 = np.sqrt(p[0] ** 2 + p[1] ** 2)
            F = (D1**2 + H**2 - A**2 - C**2) / (2 * A)
            return A, C, H, D1, D2, F

        def solve_case_C_j2(j3, A, C, D, H):
            M = A + C * np.sin(j3)
            N = -C * np.cos(j3)
            cos_term = (D * M + H * N) / (M**2 + N**2)
            sin_term = (H - N * cos_term) / (M)
            j2 = np.arctan2(sin_term, cos_term)
            return j2

        A, C, H, D1, D2, F = inv_kin_setup(p)

        # Joint 3 solution:
        theta[2, 0] = 2 * np.arctan2(C + np.sqrt(C**2 - F**2), F)
        theta[2, 1] = 2 * np.arctan2(C - np.sqrt(C**2 - F**2), F)
        theta[2, 2] = 2 * np.arctan2(C + np.sqrt(C**2 - F**2), F)
        theta[2, 3] = 2 * np.arctan2(C - np.sqrt(C**2 - F**2), F)

        # Joint 2 solution:
        theta[1, 0] = solve_case_C_j2(theta[2, 0], A, C, D1, H)
        theta[1, 1] = solve_case_C_j2(theta[2, 1], A, C, D1, H)
        theta[1, 2] = solve_case_C_j2(theta[2, 2], A, C, D2, H)
        theta[1, 3] = solve_case_C_j2(theta[2, 3], A, C, D2, H)

        # Joint 1 solution:
        theta[0, 0] = np.arctan2(
            p[1]
            / (
                self.lambda2 * np.cos(theta[1, 0])
                - self.lambda3 * np.sin(theta[1, 0] + theta[2, 0])
            ),
            p[0]
            / (
                self.lambda2 * np.cos(theta[1, 0])
                - self.lambda3 * np.sin(theta[1, 0] + theta[2, 0])
            ),
        )
        theta[0, 1] = np.arctan2(
            p[1]
            / (
                self.lambda2 * np.cos(theta[1, 1])
                - self.lambda3 * np.sin(theta[1, 1] + theta[2, 1])
            ),
            p[0]
            / (
                self.lambda2 * np.cos(theta[1, 1])
                - self.lambda3 * np.sin(theta[1, 1] + theta[2, 1])
            ),
        )
        theta[0, 2] = np.arctan2(
            p[1]
            / (
                self.lambda2 * np.cos(theta[1, 2])
                - self.lambda3 * np.sin(theta[1, 2] + theta[2, 2])
            ),
            p[0]
            / (
                self.lambda2 * np.cos(theta[1, 2])
                - self.lambda3 * np.sin(theta[1, 2] + theta[2, 2])
            ),
        )
        theta[0, 3] = np.arctan2(
            p[1]
            / (
                self.lambda2 * np.cos(theta[1, 3])
                - self.lambda3 * np.sin(theta[1, 3] + theta[2, 3])
            ),
            p[0]
            / (
                self.lambda2 * np.cos(theta[1, 3])
                - self.lambda3 * np.sin(theta[1, 3] + theta[2, 3])
            ),
        )

        # Remap theta back to phi
        phi[0, :] = theta[0, :]
        phi[1, :] = theta[1, :] - self.beta + np.pi / 2
        phi[2, :] = theta[2, :] + self.beta
        phi[3, :] = gamma * np.ones((4))

        phi = np.mod(phi + np.pi, 2 * np.pi) - np.pi

        phi_optimal = phi[:, 0]
        if np.linalg.norm(phi_optimal - phi_prev) > np.linalg.norm(
            phi[:, 1] - phi_prev
        ):
            phi_optimal = phi[:, 1]
        if np.linalg.norm(phi_optimal - phi_prev) > np.linalg.norm(
            phi[:, 2] - phi_prev
        ):
            phi_optimal = phi[:, 2]
        if np.linalg.norm(phi_optimal - phi_prev) > np.linalg.norm(
            phi[:, 3] - phi_prev
        ):
            phi_optimal = phi[:, 3]

        return phi, phi_optimal

    def quanser_arm_DH(
        self, a: float, alpha: float, d: float, theta: float
    ) -> npt.NDArray[np.float64]:
        """QUANSER_ARM_DH v 1.0 - 26th August 2020
        Denavit-Hartenberg parameters for QArm.

        Reference:
            Chapter 3. Forward and Inverse Kinematics
            Robot Modeling and Control, Spong, Hutchinson, Vidyasagar, 2006

        Args:
            self
            a (float)           :   translation  : along : x_{i}   : from : z_{i-1} : to : z_{i}
            alpha (float)       :      rotation  : about : x_{i}   : from : z_{i-1} : to : z_{i}
            d (float)           :   translation  : along : z_{i-1} : from : x_{i-1} : to : x_{i}
            theta (float)       :      rotation  : about : z_{i-1} : from : x_{i-1} : to : x_{i}
            (Standard DH Parameters are being used here)

        Returns:
            T (NDArray[float64]): transformation                   : from :     {i} : to : {i-1}
        """

        # Rotation Transformation about z axis by theta
        T_R_z = np.array(
            [
                [np.cos(theta), -np.sin(theta), 0, 0],
                [np.sin(theta), np.cos(theta), 0, 0],
                [0, 0, 1, 0],
                [0, 0, 0, 1],
            ],
            dtype=np.float64,
        )

        # Translation Transformation along z axis by d
        T_T_z = np.array(
            [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, d], [0, 0, 0, 1]], dtype=np.float64
        )

        # Translation Transformation along x axis by a
        T_T_x = np.array(
            [[1, 0, 0, a], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=np.float64
        )

        # Rotation Transformation about x axis by alpha
        T_R_x = np.array(
            [
                [1, 0, 0, 0],
                [0, np.cos(alpha), -np.sin(alpha), 0],
                [0, np.sin(alpha), np.cos(alpha), 0],
                [0, 0, 0, 1],
            ],
            dtype=np.float64,
        )

        # For a transformation FROM frame {i} TO frame {i-1}: A
        T = T_R_z @ T_T_z @ T_T_x @ T_R_x

        return T

    def within_reach(self, pos: npt.NDArray[np.float64]) -> bool:
        """This method checks if an input cartesian point is within reach of
        the QArm for a given configuration using a mesh composed of all
        possible positions for the arm.

        Args:
            self
            pos (NDArray[float64]): Position in cartesian coordinates (X, Y, Z).

        Returns:
            bool: If the point is within reach or not.
        """

        if self.armReach.contains([pos])[0]:
            return True
        else:
            return False


class Actuators:
    def __init__(self) -> None:
        """Setup function to initialize GPIOZero interface for motor and
            encoder and assign pins accordingly.

        Args:
            self

        Returns:
            None
        """

        # Define Pins
        self.PIN_M1 = 23
        self.PIN_M2 = 24
        self.PIN_C1 = 25
        self.PIN_C2 = 12
        self.ENCODER_RESOLUTION = 1050

        # Gripper Motor Init
        self.gripper_motor = Motor(self.PIN_M1, self.PIN_M2, pwm=True)
        self.gripper_motor.stop()

        # Gripper Encoder Init
        self.gripper_encoder = RotaryEncoder(self.PIN_C1, self.PIN_C2, max_steps=0)

    def move_gripper_motor_time(self, direction: str, duration: float) -> None:
        """Function to move motor either clockwise or counter clockwise.
            Direction is specified using a string.

        Args:
            self
            direction (str): Direction to move motor, either "c" or "cc"
            for "clockwise" and "counterclockwise" respectively.
            duration (float): Time to move motor for in seconds.

        Returns:
            None
        """

        start_time = time()

        if direction.lower().strip() == "cc":
            # Set Rotation to Counter-Clockwise
            rotation = True
        elif direction.lower().strip() == "c":
            # Set Rotation to Clockwise
            rotation = False
        else:
            raise Exception("Invalid Gripper Motor Control Input. Enter cc or c.")

        while time() - start_time < duration:
            if rotation:
                # Rotate Gripper Motor Counter-Clockwise
                self.gripper_motor.forward(0.25)
            else:
                # Rotate Gripper Motor Clockwise
                self.gripper_motor.backward(0.25)

        # Stopping Gripper Motor After Delay
        self.gripper_motor.stop()

    def move_gripper_motor_deg(self, direction: str, degrees: int) -> None:
        """Function to move motor either clockwise or counter clockwise.
            Direction is specified using a string.

        Args:
            self
            direction (str): Direction to move motor, either "c" or "cc"
            for "clockwise" and "counterclockwise" respectively.
            degrees (int): Relative position to move motor in degrees.

        Returns:
            None
        """

        start_steps = self.gripper_encoder.steps

        if direction.lower().strip() == "cc":
            # Set Rotation to Counter-Clockwise
            rotation = True
        elif direction.lower().strip() == "c":
            # Set Rotation to Clockwise
            rotation = False
        else:
            raise Exception("Invalid Gripper Motor Control Input. Enter cc or c.")

        # Set variables to keep track of position and change in position
        target = self.ENCODER_RESOLUTION / 360 * degrees
        position = self.gripper_encoder.steps
        prev_position = self.gripper_encoder.steps
        stuck = False
        time_stuck = None

        while abs(position - start_steps) < target:
            prev_position = position
            position = self.gripper_encoder.steps

            if rotation:
                # Rotate Gripper Motor Counter-Clockwise
                self.gripper_motor.forward(0.25)
            else:
                # Rotate Gripper Motor Clockwise
                self.gripper_motor.backward(0.25)

            if (
                abs(position - prev_position) < 3
                and abs(position - start_steps) < target
                and not stuck
            ):
                # Start counting time elapsed for stuck condition and raise flag
                time_stuck = time()
                stuck = True
            elif (
                not (
                    abs(position - prev_position) < 3
                    and abs(position - start_steps) < target
                )
                and stuck
            ):
                # Reset time and flag for stuck condition if it has subsided within the timeout period
                stuck = False
                time_stuck = None

            if stuck and time_stuck != None:
                if time() - time_stuck > 1:
                    # If it's over 1 s of stuck condition from when
                    # counting started, stop gripper motor
                    # and let the user know.
                    print(f"Stuck moving on Gripper joint.")
                    break

        # Stopping Gripper Motor After Setpoint Reached
        self.gripper_motor.stop()


if __name__ == "__main__":
    print(
        "You should be importing this as a module for your code, not running it directly."
    )
