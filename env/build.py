import pybullet as p

def add_box(box, client, rgba=(0.7, 0.7, 0.7, 1)):
    x0, x1, y0, y1, z0, z1 = box
    half = [(x1-x0)/2, (y1-y0)/2, (z1-z0)/2]                 # half the size along x, y, z
    center = [(x0+x1)/2, (y0+y1)/2, (z0+z1)/2]               # midpoint along x, y, z
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=half, physicsClientId=client)
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=half, rgbaColor=rgba, physicsClientId=client)
    return p.createMultiBody(baseMass= 0 ,  # 0 = static, never moves
                             baseCollisionShapeIndex=col,
                             baseVisualShapeIndex=vis,
                             basePosition=center,
                             physicsClientId=client)