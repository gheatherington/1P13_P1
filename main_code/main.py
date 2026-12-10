"""Warehouse order system for ENG 1P13 Project 1: Robotic End Effector System.

Logs a user in (or signs them up), scans the barcode for an order, looks up
each product's price in products.csv, and uses the Q-Arm and the team's end
effector to pack each product into the shipping container. It then prints an
invoice and saves the order to orders.csv. When the user is finished, it
prints a summary of all of their orders.

Team Tues-58:
    Gavin Heatherington, heatherg, 400664089
    Srishail Regmi, regmis3, 400705339
    Alvin Su, sua24, 400696035
    Nathan Shweihat, shweihan, 400717295
"""

import random
import sys

from time import sleep

import bcrypt


sys.path.append("../")

from Common.qarm_interface_wrapper import BarcodeScanner, QArmInterface


## Constants
STORAGE_POS = [0.016469658824321953, -0.35458571890150686, 0.2511194405490522]
FULL_GRIPPER_RANGE = 400
LIFT_ANGLE = -20
OBJECTS = {
    "sponge": (
        [0.5878844379968267, 0.19676607142576236, 0.09644833619012624],
        300,
        False,
    ),
    "bottle": (
        [0.5792988574997032, 0.12450445528623352, 0.1130888651494068],
        300,
        False,
    ),
    "rook": ([0.5792988574997032, 0.06450445528623352, 0.0880888651494068], 300, False),
    "d12": ([0.6092988574997032, -0.00050445528623352, 0.0550888651494068], 200, False),
    "witchhat": (
        [0.5888276294892313, -0.07503025707167419, 0.070380693883523255],
        300,
        False,
    ),
    "bowl": (
        [0.5978642026024061, -0.1400531885501351, 0.050545120066510315],
        300,
        True,
    ),
}
HOLD_POWER = 0.15  # fraction of full power; tune it (0.1 to 0.25)


PASSWORD_SYMBOLS = [
    "!",
    ".",
    "@",
    "#",
    "$",
    "%",
    "^",
    "&",
    "*",
    "(",
    ")",
    "_",
    "[",
    "]",
]

MIN_DISCOUNT = 5
MAX_DISCOUNT = 50
TAX_RATE = 0.13

PRODUCTS_FILE = "products.csv"
ORDERS_FILE = "orders.csv"
USERS_FILE = "users.csv"

GRIPPER_IMPLEMENTATION = 1


def main():
    """Run the warehouse ordering system from login to the final summary.

    Welcomes the user and logs them in with authenticate(). Then, in a loop,
    scans an order's barcode, looks up the products, packs them with the
    Q-Arm and completes the order, until the user says they are finished.
    Ends by printing the user's customer_summary() and closing the Q-Arm
    connection.

    Team function: Gavin Heatherington, Srishail Regmi, Alvin Su,
    Nathan Shweihat

    Parameters:
        None

    Returns:
        None

    Inputs:
        User input and barcode scanner input.

    Outputs:
        Printed messages from logging in, invoices, the order summary and
        the Q-Arm's actions."""
    print("Welcome User!")

    userid = authenticate()

    select_another = ""
    while select_another not in ("n", "no"):
        print("Scan the barcode")
        products = scan_barcode()

        product_list = lookup_products(products)

        if product_list != []:
            pack_products(product_list)
            complete_order(userid, product_list)
        else:
            print("Product list was empty")

        # handle bad cases
        select_another = (
            input("Would you like to select more products? (y/n): ").lower().strip()
        )
        while select_another not in ("y", "yes", "n", "no"):
            print("Please provide a valid input")
            select_another = (
                input("Would you like to select more products? (y/n): ").lower().strip()
            )

    customer_summary(userid)
    arm.end_arm_connection()


def lookup_products(products):
    """Look up the price of each scanned product in products.csv.

    Author: Gavin Heatherington

    Parameters:
        products (str): product names separated by spaces.

    Returns:
        list: a 2D list of the products found, as [[name, price], ...], where
        name is a str and price is a float. Products stay in the order they
        were scanned, and duplicates are kept.

    Outputs:
        Prints a warning for each product that is not in products.csv. That
        product is skipped and left out of the returned list."""

    try:
        file = open(PRODUCTS_FILE, "r")
    except FileNotFoundError:
        print(f"No {PRODUCTS_FILE} exits.")
        open(PRODUCTS_FILE, "w").close()
        file = open(PRODUCTS_FILE, "r")

    product_list = [
        [],
        [],
        [],
    ]  # [0] = names, [1] = prices (same index = same product), [2] = original name

    for line in file:
        line = line.strip()
        if line == "":
            continue
        name, price = line.split(",")
        product_list[0].append(name.strip().lower())
        product_list[1].append(float(price))
        product_list[2].append(name.strip())

    file.close()

    return_list = []

    for product in products.split():
        key = product.lower()
        if key in product_list[0]:
            index = product_list[0].index(key)
            price = product_list[1][index]
            name = product_list[2][index]
            return_list.append([name, price])
        else:
            print(f"Warning: {product} not found in {PRODUCTS_FILE}.")

    return return_list


def pickup_object(position, angle, grip):
    """Move one object from the tray to the shipping container with the Q-Arm.

    Opens the gripper, moves to the object, closes the gripper on it, lifts
    it, carries it to the drop-off position (STORAGE_POS), releases it and
    returns the arm home. Used by pack_products().

    Team function: Gavin Heatherington, Srishail Regmi, Alvin Su,
    Nathan Shweihat

    Parameters:
        position (list): the object's [x, y, z] pick-up position in metres.
        angle (float): how many degrees to turn the gripper motor to grip
            the object.

    Returns:
        None

    Outputs:
        Q-Arm and gripper motor commands."""
    arm.rotate_gripper(-FULL_GRIPPER_RANGE)
    arm.home()
    arm.set_arm_position(position)
    sleep(1)
    arm.rotate_gripper(angle)
    if grip:
        arm.gripper_actuator.gripper_motor.backward(HOLD_POWER)  # keep squeezing
    sleep(1)

    arm.rotate_shoulder(LIFT_ANGLE)
    arm.home()
    arm.set_arm_position(STORAGE_POS)
    if grip:
        arm.gripper_actuator.gripper_motor.stop()  # Stop holding
    arm.rotate_gripper(-FULL_GRIPPER_RANGE)
    arm.home()


def pack_products(product_list):
    """Pack each product in the order into the shipping container with the Q-Arm.

    Finds each product's pick-up position and grip angle in OBJECTS and calls
    pickup_object() to move it. Products with no saved position are skipped
    with a message.

    Team function: Gavin Heatherington, Srishail Regmi, Alvin Su,
    Nathan Shweihat

    Parameters:
        product_list (list): a 2D list of products, [[name, price], ...],
            as returned by lookup_products().

    Returns:
        None

    Outputs:
        Q-Arm motor commands, and a printed message confirming each product
        packed (or saying it was skipped)."""
    for name, _ in product_list:
        clean_name = name.lower().strip()
        if clean_name not in OBJECTS:
            print(f"Invalid object: {name}")
            continue

        position, angle, grip = OBJECTS[clean_name]
        pickup_object(position, angle, grip)
        print(f"{name} was successfully picked up")


def read_users(file):
    """Read every saved account from an open users.csv file.

    Helper for sign_up() and authenticate(), so both read the file the same
    way. Each line of the file is "userid,hashed_password". Blank lines are
    skipped.

    Author: Alvin Su

    Parameters:
        file (file): users.csv, already opened for reading.

    Returns:
        tuple: two lists, (userids, passwords). userids holds each userid
        (str) and passwords holds the matching bcrypt hash (str), so the
        same index in both lists belongs to the same account.

    Outputs:
        None"""
    userids = []
    passwords = []

    for line in file:
        line = line.strip()
        # skip empty lines (sign_up() starts each new account on a new line)
        if line == "":
            continue

        # user_info[0] is the userid, user_info[1] is the hashed password
        user_info = line.split(",")
        userids.append(user_info[0])
        passwords.append(user_info[1])

    return userids, passwords


def sign_up():
    """Create a new user account with a unique userid and a secure password.

    Asks for a userid until it isn't already in users.csv (creating the file
    if it doesn't exist yet). Then asks for a password until it is at least 6
    characters long and has an uppercase letter, a lowercase letter, a digit
    and a symbol from !.@#$%^&*()_[]. The password is hashed with bcrypt
    before it is saved, so it is never stored as plain text.

    Author: Alvin Su

    Parameters:
        None

    Returns:
        None

    Inputs:
        The new userid and password from the user, and users.csv.

    Outputs:
        Adds a line "userid,hashed_password" to users.csv. Prints a message
        if the userid is taken or the password is too weak, and confirms when
        the account is created."""

    try:
        file = open(USERS_FILE, "r")
    except FileNotFoundError:
        open(USERS_FILE, "w").close()
        file = open(USERS_FILE, "r")

    userids, _ = read_users(file)
    file.close()

    userid = ""
    while userid == "":
        userid = input("Enter UserID: ").strip()
        if userid == "":
            print("UserID cannot be empty.")
            continue

        if "," in userid:
            print("UserID cannot contain commas (',')")
            userid = ""
            continue

        for _id in userids:
            if userid == _id:
                print(f"{userid} is already taken")
                userid = ""

    password = ""
    while password == "":
        length, upper_case, lower_case, digit, special = (
            False,
            False,
            False,
            False,
            False,
        )
        message = "Password has the following issues: "

        pass_input = input("Enter Password: ").strip()

        if len(pass_input) < 6:
            message += "less than 6 characters, "
        else:
            length = True

        for char in pass_input:
            if not upper_case and char.isupper():
                upper_case = True
                continue

            if not lower_case and char.islower():
                lower_case = True
                continue

            if not digit and char.isdigit():
                digit = True
                continue

            if char in PASSWORD_SYMBOLS:
                special = True

        if not upper_case:
            message += "missing an uppercase, "
        if not lower_case:
            message += "missing a lowercase, "
        if not special:
            message += "missing a special symbol, "
        if not digit:
            message += "missing a digit, "

        if length and upper_case and lower_case and digit and special:
            password = pass_input
            continue

        print(message[:-2] + ".")  # remove the last ', '

    hashed_password = bcrypt.hashpw(password.encode("utf-8"), bcrypt.gensalt()).decode(
        "utf-8"
    )
    file = open(USERS_FILE, "a")
    file.write(f"\n{userid},{hashed_password}")
    file.close()
    print("Account created! Please log in.")


def authenticate():
    """Log a user in with their userid and password.

    Asks if the user has an account and calls sign_up() if they don't. Then
    asks for a userid until it matches one in users.csv, and for a password
    until it matches that user's hashed password (checked with bcrypt).

    Author: Alvin Su

    Parameters:
        None

    Returns:
        str: the userid of the user who logged in.

    Inputs:
        The user's answers and credentials, and users.csv.

    Outputs:
        Printed messages for an invalid userid or password, and a success
        message once logged in."""

    has_account = input("Do You Have An Account (y/n)? ").lower().strip()
    while has_account not in ("y", "yes", "n", "no"):
        print("Please provide a valid input.")
        has_account = input("Do You Have An Account (y/n)? ").lower().strip()

    if has_account in ("n", "no"):
        sign_up()

    try:
        file = open(USERS_FILE, "r")
    except FileNotFoundError:
        print(
            f"No {USERS_FILE} file exists, you must not have an account. Please create one."
        )
        sign_up()
        file = open(USERS_FILE, "r")

    userids, passwords = read_users(file)
    file.close()

    if userids == []:
        print(
            "No users have been created yet you must not have an account. Please create an account."
        )
        sign_up()
        file = open(USERS_FILE, "r")
        userids, passwords = read_users(file)
        file.close()

    userid = input("Enter UserID: ").strip()
    while userid not in userids:
        print("Please provide a valid ID for an existing account.")
        userid = input("Enter UserID: ").strip()

    user_index = userids.index(userid)

    password = input("Enter Password: ").strip()
    while not bcrypt.checkpw(
        password.encode("utf-8"), passwords[user_index].encode("utf-8")
    ):
        print("Password was incorrect please try again.")
        password = input("Enter Password: ").strip()

    print("Login Successful")

    return userid


def complete_order(userid, product_list):
    """
    Process one order, work out the total, save the order to a file, and print a receipt.

    Adds 13% tax to the subtotal, then takes off a random discount of 5% to 50%.

    Author: Srishail Regmi

    Parameters:
        userid (str): the name of the customer placing the order
        product_list (list): each item is a list of [product name (str), price (float)]

    Returns:
        None

    Outputs:
        Adds one line to orders.csv, prints the receipt, and prints how many
        orders the user has placed so far
    """

    # discount is a random whole number percent from 5 to 50
    discount = random.randint(MIN_DISCOUNT, MAX_DISCOUNT)
    total = 0

    # add up the price of every product, the price is at index 1 of each item
    for product in product_list:
        total += product[1]
    # subtotal is the price before tax and discount
    subtotal = round(total, 2)
    # tax is 13% of the subtotal
    tax_amount = round(TAX_RATE * subtotal, 2)
    # the discount comes off the price after tax has been added
    discount_amount = round((subtotal + tax_amount) * (discount / 100), 2)
    # final price, rounded to 2 decimals since it's money
    total_cost = round(subtotal + tax_amount - discount_amount, 2)
    # "a" so new orders get added to the end instead of erasing old ones
    file = open(ORDERS_FILE, "a")
    # userid and total cost go first on the line
    file.write(f"{userid}, {total_cost:.2f}")
    # then the name of each product bought
    for product in product_list:
        file.write(f", {product[0]}")
    # new line so the next order starts on its own line
    file.write("\n")

    file.close()

    # Get users total orders
    file = open(ORDERS_FILE)
    orders = 0
    for line in file:
        if line.split(",")[0].strip() == userid:
            orders += 1
    file.close()

    # lines used to split up the receipt
    double_dash = "============================================"
    dash = "--------------------------------------------"

    print(f"\033[0;40m{double_dash}")
    print("Products                               Price")
    print(dash)

    # one line per product, name on the left and price lined up on the right
    for product in product_list:
        print(f"\033[0;30m{product[0]:<27}", end="")
        print(f"{product[1]:>17.2f}")

    print()

    # totals section of the receipt
    print(f"{'Subtotal':<26} {subtotal:>17.2f}")
    print(f"{'Tax':<26} {tax_amount:>17.2f}")
    print(f"{'Discount':<26} {discount_amount:>17.2f}")
    print(dash)
    print(f"\033[0;40m{'Total':<26} {total_cost:>17.2f}")
    print(f"Total Orders: {orders}")
    print(double_dash)


def customer_summary(userid):
    """Print a receipt-style summary of all the orders from one customer.
    Author: Nathan Shweihat
    Parameters: userid (str) - the customer's id to look up in orders.csv
    Outputs: Printed receipt summary of userid, total orders, total spent, and the quantity of each product
    Return: none"""

    try:
        file = open(ORDERS_FILE, "r")
    except FileNotFoundError:
        print("No Orders.")
        return

    # Initializing variables
    total_orders = 0
    total_spent = 0
    num_sponge = 0
    num_bottle = 0
    num_rook = 0
    num_dice = 0
    num_witchhat = 0
    num_bowl = 0

    for line in file:
        line = line.strip().split(",")
        if len(line) >= 2 and line[0] == userid:
            total_orders += 1
            total_spent += float(line[1])

            for item in line[2:]:
                item = item.strip().lower()

                if item == "sponge":
                    num_sponge += 1
                elif item == "bottle":
                    num_bottle += 1
                elif item == "rook":
                    num_rook += 1
                elif item == "d12":
                    num_dice += 1
                elif item == "witchhat":
                    num_witchhat += 1
                elif item == "bowl":
                    num_bowl += 1
    file.close()

    if total_orders == 0:
        print("No Orders.")
    else:
        gap = "\t" * 2
        print("\033[0;40m==========================")
        print(f"\033[0;40mUserid {userid:>19}")
        print(f"\033[1;34mTotal Orders {total_orders:>13}")
        print(f"Total Spent {total_spent:>14.2f}")
        print("--------------------------")
        print(f"\033[0;40mItem{gap}       Qty")
        print()
        print(f"\033[1;34mSponge {num_sponge:>19}\033[92m")
        print(f"Bottle {num_bottle:>19}")
        print(f"Rook {num_rook:>21}")
        print(f"D12 {num_dice:>22}")
        print(f"Witch Hat {num_witchhat:>16}")
        print(f"Bowl {num_bowl:>21}")
        print(f"\033[0;40m==========================\033[0m")


if __name__ == "__main__":
    arm = QArmInterface(GRIPPER_IMPLEMENTATION)

    scan_barcode = BarcodeScanner.scan_barcode

    main()
