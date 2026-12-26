
import numpy as np
from solver import solve_fk_sweep

# 1. ROBOT CONFIGURATION

L1 = 300
L2 = 220

xbase = 0
ybase = 0

N = 100

home_angles = (0, 0)


# 2. DEFINE ALL 4 CASES

cases = {
    "Case 1": {
        "pick": (350, -150),
        "place": (-200, 300)
    },

    "Case 2": {
        "pick": (450, 400),
        "place": (200, 200)
    },

    "Case 3": {
        "pick": (30, 40),
        "place": (250, 100)
    },

    "Case 4": {
        "pick": (250, 100),
        "place": (220, 140)
    }
}


# 3. WORKSPACE CHECKING

def check_workspace(target):

    x, y = target

    radius = np.sqrt(
        (x - xbase)**2 +
        (y - ybase)**2
    )

    if radius > L1 + L2:
        print("Error: Target Too Far (Out of Reach)")
        return False

    if radius < abs(L1 - L2):
        print("Error: Target Too Close (Inner Dead-Zone)")
        return False

    return True


# 4. SELECT ELBOW POSTURE

def select_posture(left, right, curr):

    theta1_curr, theta2_curr = curr

    if left is None and right is None:
        return None

    if left is None:
        print("Selected: Elbow-Right")
        return right

    if right is None:
        print("Selected: Elbow-Left")
        return left

    left_travel = (
        abs(left[0] - theta1_curr) +
        abs(left[1] - theta2_curr)
    )

    right_travel = (
        abs(right[0] - theta1_curr) +
        abs(right[1] - theta2_curr)
    )

    print("Left Travel:", round(left_travel, 1))
    print("Right Travel:", round(right_travel, 1))

    if left_travel < right_travel:
        print("Selected: Elbow-Left")
        return left

    else:
        print("Selected: Elbow-Right")
        return right


# 5. INTERPOLATE JOINT ANGLES

def interpolate(start, end, n):

    theta1_values = np.linspace(start[0], end[0], n)
    theta2_values = np.linspace(start[1], end[1], n)

    angle_list = []

    for i in range(n):
        angle_list.append((
            float(theta1_values[i]),
            float(theta2_values[i])
        ))

    return angle_list


# 6. CHECK SOLVER ACCURACY

def validate_solutions(solutions):

    if solutions["errors"]["left"] >= 1.0:
        solutions["left"] = None

    if solutions["errors"]["right"] >= 1.0:
        solutions["right"] = None

    return solutions


# 7. PLAN ROBOT MOVEMENT

def plan_motion(pick_xy, place_xy):

    current_angles = home_angles

    # Solve Pick

    print("\nSOLVING PICK TARGET")

    pick_solutions = solve_fk_sweep(
        pick_xy[0],
        pick_xy[1],
        current_angles[0],
        current_angles[1]
    )

    pick_solutions = validate_solutions(pick_solutions)

    pick_angles = select_posture(
        pick_solutions["left"],
        pick_solutions["right"],
        current_angles
    )

    if pick_angles is None:
        print("No accurate solution for Pick target.")
        return None

    # Home -> Pick

    home_to_pick = interpolate(
        current_angles,
        pick_angles,
        N
    )

    # Solve Place

    print("\nSOLVING PLACE TARGET")

    current_angles = pick_angles

    place_solutions = solve_fk_sweep(
        place_xy[0],
        place_xy[1],
        current_angles[0],
        current_angles[1]
    )

    place_solutions = validate_solutions(place_solutions)

    place_angles = select_posture(
        place_solutions["left"],
        place_solutions["right"],
        current_angles
    )

    if place_angles is None:
        print("No accurate solution for Place target.")
        return None

    # Pick -> Place

    pick_to_place = interpolate(
        current_angles,
        place_angles,
        N
    )

    full_motion = home_to_pick + pick_to_place[1:]

    return (
        full_motion,
        pick_angles,
        place_angles,
        pick_solutions,
        place_solutions
    )


# 8. RUN ALL CASES

def run_all_cases():

    print("\n==============================================")
    print("       SCARA PICK AND PLACE ROBOT")
    print("             ALL 4 CASES")
    print("==============================================")

    results = {}

    for case_name, case_data in cases.items():

        pick_xy = case_data["pick"]
        place_xy = case_data["place"]

        print("----------------------------------------------")
        print("                 ", case_name)
        print("----------------------------------------------")

        # Check workspace

        print("\nChecking pick target:", pick_xy)
        pick_valid = check_workspace(pick_xy)

        print("\nChecking place target:", place_xy)
        place_valid = check_workspace(place_xy)

        if pick_valid and place_valid:

            result = plan_motion(pick_xy, place_xy)

            if result is not None:

                motion, pick_angles, place_angles, pick_solutions, place_solutions = result

                results[case_name] = result

                print("\nMOVEMENT RESULTS")

                print("Pick Angles:", pick_angles)
                print("Place Angles:", place_angles)

                print("Total Animation Points:", len(motion))

                print("\nFirst Point:", motion[0])
                print("Last Point:", motion[-1])

                print("\nPick Errors (mm):")
                print("  Left :", round(pick_solutions["errors"]["left"], 3))
                print("  Right:", round(pick_solutions["errors"]["right"], 3))

                print("\nPlace Errors (mm):")
                print("  Left :", round(place_solutions["errors"]["left"], 3))
                print("  Right:", round(place_solutions["errors"]["right"], 3))

                print("\nStatus: SUCCESS")

            else:

                print("\nMovement cancelled.")
                print("No accurate solution found.")

                results[case_name] = None

        else:

            print("\nMovement cancelled.")
            print("One or both targets are unreachable.")

            results[case_name] = None

    # FINAL SUMMARY

    print("------------------------------------------")
    print("|              FINAL SUMMARY             |")
    print("------------------------------------------")

    for case_name, result in results.items():

        if result is not None:
            print(case_name, ": SUCCESS")
        else:
            print(case_name, ": FAILED")

    print("--------------------------------------------")
    print("[             ALL CASES COMPLETED           ]")
    print("--------------------------------------------")


# 9. MAIN PROGRAM

if __name__ == "__main__":

    run_all_cases()
