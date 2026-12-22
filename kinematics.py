import numpy as np

X_BASE = 0.0        
Y_BASE = 0.0        
THETA_BASE = 0.0   

L1 = 300.0          #Upper arm length 
L2 = 220.0          #Forearm length 

R_MAX = L1 + L2     #520.0 mm
R_MIN = abs(L1 - L2) #80.0 mm


def transform_2d(theta_deg, dx, dy):
    theta_rad = np.radians(theta_deg)
    c = np.cos(theta_rad)
    s = np.sin(theta_rad)
    
    return np.array([
        [c, -s, dx],
        [s,  c, dy],
        [0.0, 0.0, 1.0]
    ])


def forward_kinematics(theta1_deg, theta2_deg):
    T_world_base = transform_2d(THETA_BASE, X_BASE, Y_BASE)
 
    T_world_elbow = T_world_base @ transform_2d(theta1_deg, 0, 0) @ transform_2d(0, L1, 0)
    
    T_world_wrist = (
        T_world_base
        @ transform_2d(theta1_deg, 0, 0)
        @ transform_2d(theta2_deg, L1, 0)
        @ transform_2d(0, L2, 0)
    )
    
    elbow_xy = (float(T_world_elbow[0, 2]), float(T_world_elbow[1, 2]))
    wrist_xy = (float(T_world_wrist[0, 2]), float(T_world_wrist[1, 2]))
    
    return elbow_xy, wrist_xy


def check_workspace(x_target, y_target):
    r = np.sqrt((x_target - X_BASE) ** 2 + (y_target - Y_BASE) ** 2)
    
    if r > R_MAX:
        print(f"Target ({x_target}, {y_target}) mm -> r = {r:.2f} mm: Error: Target Too Far (Out of Reach)")
        return False
    elif r < R_MIN:
        print(f"Target ({x_target}, {y_target}) mm -> r = {r:.2f} mm: Error: Target Too Close (Inner Dead-Zone)")
        return False
    
    return True


if __name__ == "__main__":
    print("Core Kinematics Verification")
    test_angles = [
        (0, 0, (520, 0)),
        (90, 0, (0, 520)),
        (0, 90, (300, 220)),
        (0, 180, (80, 0)),
    ]
    
    for t1, t2, expected in test_angles:
        elbow, wrist = forward_kinematics(t1, t2)
        print(f"θ1={t1:>3}°, θ2={t2:>3}° | Elbow: ({elbow[0]:6.1f}, {elbow[1]:6.1f}) | "
              f"Wrist: ({wrist[0]:6.1f}, {wrist[1]:6.1f}) | Expected: {expected}")
    
    print("\nWorkspace Boundary Check")
    test_targets = [
        (350, -150),  # Nominal (Case 1)
        (450, 400),   # Too Far (Case 2)
        (30, 40),     # Dead-Zone (Case 3)
    ]
    for tx, ty in test_targets:
        if check_workspace(tx, ty):
            r = np.sqrt((tx - X_BASE) ** 2 + (ty - Y_BASE) ** 2)
            print(f"Target ({tx}, {ty}) mm -> r = {r:.2f} mm: Valid (Within Workspace)")
