"""Static world: one list of axis-aligned boxes, shared by PyBullet and the planner.
Box format: (x_min, x_max, y_min, y_max, z_min, z_max), metres, z up."""

# Hall dimensions (small, for the default Crazyflie)
L, W, H = 6.0, 4.0, 2.0     # length (x), width (y), height (z)
T = 0.1                     # wall thickness

# Hatch in the front wall (x = L)
S = 0.4                     # hatch size (square)
HATCH_Y = W / 2             # centre of the hatch in y
HATCH_Z = 0.8               # height of the lower edge

D = 0.5                     # distance of the waypoints in front of / behind the wall

# Region in which the planner may sample: the hall plus a strip outside the hatch.
# Floor is not a box, so z starts slightly above it.
BOUNDS = (0, L + 2 * D, 0, W, 0.1, H)

# Shelves (racks across the hall, aisle on alternating sides)
SHELF_D = 0.3               # depth of a shelf (in x)
SHELF_H = H                 # full height: the drone must go around, not over
AISLE = 1.2                 # width of the aisle next to each shelf


def hall_boxes():
    boxes = []

    # Side walls
    boxes.append((0, L, 0, T, 0, H))                 # left wall 
    boxes.append((0, L, W - T, W, 0, H))             # right wall 

    # Back wall (x = 0) and ceiling
    boxes.append((0, T, 0, W, 0, H))                 # back wall

    # Front wall (x = L) with hatch: 4 boxes around the opening
    x0, x1 = L - T, L
    boxes.append((x0, x1, 0, W, 0, HATCH_Z))         # below the hatch  
    boxes.append((x0, x1, 0, W, round(HATCH_Z + S, 1), H))     # above the hatch
    boxes.append((x0, x1, 0, HATCH_Y - S / 2, HATCH_Z, round(HATCH_Z + S, 1))) # left of the hatch
    boxes.append((x0, x1, HATCH_Y + S / 2, W, HATCH_Z, round(HATCH_Z + S, 1))) # right of the hatch

    # Shelves
    boxes.append((2.0, 2.0 + SHELF_D, 0, W - AISLE, 0, SHELF_H))   # shelf 1: aisle at y = W side
    boxes.append((3.8, 3.8 + SHELF_D, AISLE, W, 0, SHELF_H))       # shelf 2: x ≈ 3.8, aisle at y = 0 side
    return boxes

def ceiling_box():
    """The ceiling separately, so we can draw it transparent and look inside."""
    return (0, L, 0, W, H - T, H)   


def all_boxes():
    """Every static obstacle: use this for the planner and collision checks."""
    return hall_boxes() + [ceiling_box()]


START = (1.0, W / 2, 0.3)                            # on the floor, near the back wall
W_IN  = (L - D, HATCH_Y, HATCH_Z + S / 2)              # D in front of the wall, inside
W_OUT = (L + D, HATCH_Y, HATCH_Z + S / 2)          # D behind the wall, outside

GOAL = W_OUT #change when destination is defined
