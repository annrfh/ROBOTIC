import numpy as np

X_BASE = 0.0
Y_BASE = 0.0
THETA_BASE = 0.0

L1 = 300.0  #Upper arm length
L2 = 220.0  #Forearm length

R_MAX = L1 + L2
R_MIN = abs(L1 - L2)


#Step 1
def transform_2d(theta_deg, dx, dy):
    rad = np.radians(theta_deg)
    c = np.cos(rad)
    s = np.sin(rad)

    return np.array([
        [c, -s, dx],
        [s,  c, dy],
        [0.0, 0.0, 1.0]
    ])


#Step 2
def forward_kinematics(theta1, theta2):
    T_world_base = transform_2d(THETA_BASE, X_BASE, Y_BASE)

    T_world_elbow = (
        T_world_base
        @ transform_2d(theta1, 0.0, 0.0)
        @ transform_2d(0.0, L1, 0.0)
    )

    T_world_wrist = (
        T_world_base
        @ transform_2d(theta1, 0.0, 0.0)
        @ transform_2d(theta2, L1, 0.0)
        @ transform_2d(0.0, L2, 0.0)
    )

    elbow = (T_world_elbow[0, 2], T_world_elbow[1, 2])
    wrist = (T_world_wrist[0, 2], T_world_wrist[1, 2])
    return elbow, wrist


# Step 3
def check_workspace(x_target, y_target):
    r = np.sqrt((x_target - X_BASE) ** 2 + (y_target - Y_BASE) ** 2)

    if r > R_MAX:
        print("Error: Target Too Far (Out of Reach)")
        return False
    if r < R_MIN:
        print("Error: Target Too Close (Inner Dead-Zone)")
        return False
    return True
