"""Looks up product prices for the P1 warehouse ordering system.

Contains lookup_products(), which takes a string of scanned product names,
finds each one in products.csv, and returns the matching names and prices
for packing and invoicing.

Gavin Heatherington, 400664089
ENG 1P13, Project 1: Robotic End Effector System"""

## Constants
PRODUCTS_FILE = "products.csv"


def lookup_products(products):
    """Look up the price of each scanned product in products.csv.

    Parameters:
        products (str): product names separated by spaces.

    Returns:
        list: a 2D list of the products found, as [[name, price], ...], where
        name is a str and price is a float. Products stay in the order they
        were scanned, and duplicates are kept.

    Outputs:
        Prints a warning for each product that is not in products.csv. That
        product is skipped and left out of the returned list."""
    file = open(PRODUCTS_FILE, "r")

    product_list = [[], []]  # [0] = names, [1] = prices (same index = same product)

    for line in file:
        line = line.strip()
        if line == "":
            continue
        name, price = line.split(",")
        product_list[0].append(name.strip())
        product_list[1].append(float(price))

    file.close()

    return_list = []

    for product in products.split():
        if product in product_list[0]:
            price = product_list[1][product_list[0].index(product)]
            return_list.append([product, price])
        else:
            print(f"Warning: {product} not found in {PRODUCTS_FILE}.")

    return return_list
