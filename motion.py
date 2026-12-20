
import numpy as np

#1.ROBOT CONFIGURATION

L1 = 300 #upper arm length
L2 = 220 #forearm arm length

xbase = 0 #base X position
ybase = 0 #base y position

pick_xy = (350, -150) #object pickup location
place_xy = (-200, 300) #object placement location

N = 100 #interpolation points per segment

home_angles = (0, 0) #starting joint angles


#2. WORKSPACE CHECKING

def check_workspace(target):

    x, y = target

    radius = np.sqrt(
        (x - xbase)**2 +
        (y - ybase)**2
    )

    if radius > L1 + L2: #check outer boundary
        print("Error: Target Too Far (Out of Reach)")
        return False

    if radius < abs(L1 - L2): #inner boundary
        print("Error: Target Too Close (Inner Dead-Zone)")
        return False

    return True


#3.SELECT ELBOW POSTURE

def select_posture(left, right, curr):

    theta1_curr, theta2_curr = curr

    # Calculate left posture travel
    left_travel = (
        abs(left[0] - theta1_curr) +
        abs(left[1] - theta2_curr)
    )

    # Calculate right posture travel
    right_travel = (
        abs(right[0] - theta1_curr) +
        abs(right[1] - theta2_curr)
    )

    print("Left Travel:", left_travel)
    print("Right Travel:", right_travel)

    if left_travel < right_travel:
        print("Selected: Elbow-Left")
        return left

    else:
        print("Selected: Elbow-Right")
        return right



# 4. INTERPOLATE JOINT ANGLES

def interpolate(start, end, n):

    theta1_values = np.linspace(start[0], end[0], n)
    theta2_values = np.linspace(start[1], end[1], n)

    angle_list = []

    for i in range(n):
        angle_list.append((
            theta1_values[i],
            theta2_values[i]
        ))

    return angle_list



# 5. PLAN ROBOT MOVEMENT


def plan_motion(pick_solutions, place_solutions): #combine both movement segments

    current_angles = home_angles

    # Home -> Pick
    print("\nHOME TO PICK")

    #choose best pick solution
    pick_angles = select_posture(
        pick_solutions["left"],
        pick_solutions["right"],
        current_angles
    )

    home_to_pick = interpolate(
        current_angles,
        pick_angles,
        N
    )

    # Pick -> Place
    print("\nPICK TO PLACE")

    current_angles = pick_angles

    place_angles = select_posture(
        place_solutions["left"],
        place_solutions["right"],
        current_angles
    )

    pick_to_place = interpolate(
        current_angles,
        place_angles,
        N
    )

    # Combine movement lists without duplicating pick
    full_motion = home_to_pick + pick_to_place[1:]

    return full_motion, pick_angles, place_angles



# 6. MAIN PROGRAM

if __name__ == "__main__":

    print("--------SCARA PICK AND PLACE ROBOT-------")

    # Check BOTH targets before planning
    pick_valid = check_workspace(pick_xy)
    place_valid = check_workspace(place_xy)

    if pick_valid and place_valid:

        # DUMMY DATA FOR INITIAL TESTING
        # Replace these with Auji's actual solver results.

        pick_solutions = {
            "left": (40, -60),
            "right": (10, 70)
        }

        place_solutions = {
            "left": (50, -40),
            "right": (20, 60)
        }

        motion, pick_angles, place_angles = plan_motion(
            pick_solutions,
            place_solutions
        )

        print("\nMOVEMENT RESULTS")
        print("Pick Angles:", pick_angles)
        print("Place Angles:", place_angles)
        print("Total Animation Points:", len(motion))

        print("\nFirst Point:", motion[0])
        print("Last Point:", motion[-1])

    else:
        print("\nMovement cancelled.")
        print("One or both targets are unreachable.")
