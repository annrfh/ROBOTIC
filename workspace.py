from kinematics import check_workspace    # import function
from kinematics import forward_kinematics 
from motion import plan_motion
from math import hypot

print("\n===== WORKSPACE BOUNDARY TESTING =====")
print("Min boundary :", check_workspace(80,0))     # Boundary test
print("Max boundary :",check_workspace(520,0))
print("Below min :",check_workspace(79,0))
print("Above max :",check_workspace(521,0))


print("\n===== WORKSPACE CASE VALIDATION =====")
pick_valid = check_workspace(350,-150)    # Case 1
place_valid = check_workspace(-200,300)
print ("CASE 1 :",pick_valid and place_valid)

pick_valid = check_workspace(450, 400)    # Case 2
place_valid = check_workspace(200,200)
print ("CASE 2 :",pick_valid and place_valid)
if not (pick_valid and place_valid) : print("Movement cancelled : unreachable target")

pick_valid = check_workspace(30, 40)      # Case 3
place_valid = check_workspace(250, 100)
print ("CASE 3 :",pick_valid and place_valid)
if not (pick_valid and place_valid) : print("Movement cancelled : unreachable target")

pick_valid = check_workspace(250, 100)    # Case 4
place_valid = check_workspace(220, 140)
print ("CASE 4 :",pick_valid and place_valid)


# Independent wrist accuracy verification - Case 1
print("\n===== CASE 1: INDEPENDENT WRIST ACCURACY =====")
result = plan_motion((350,-150),(-200,300))
pick_angles = result[1]
place_angles = result[2]

print("Pick angles:", pick_angles)
print("Place angles:", place_angles)

elbow, wrist = forward_kinematics(pick_angles[0], pick_angles[1])
error = hypot(wrist[0] - 350, wrist[1] - (-150))

print("Actual pick wrist:", (round(wrist[0], 3), round(wrist[1], 3)))
print("Pick wrist error:", round(error, 3))
print("Pick accuracy passed:", error < 1)

# Case 1 place accuracy
elbow, wrist = forward_kinematics(place_angles[0], place_angles[1])
error = hypot(wrist[0] - (-200), wrist[1] - 300)

print("Actual place wrist:", (round(wrist[0], 3), round(wrist[1], 3)))
print("Place wrist error:", round(error, 3))
print("Place accuracy passed:", error < 1)

# Independent wrist accuracy verification - Case 4
print("\n===== CASE 4: INDEPENDENT WRIST ACCURACY =====")
result = plan_motion((250,100),(220,140))
pick_angles = result[1]
place_angles = result[2]

print("Pick angles:", pick_angles)
print("Place angles:", place_angles)

elbow, wrist = forward_kinematics(pick_angles[0], pick_angles[1])
error = hypot(wrist[0] - 250, wrist[1] - 100)

print("Actual pick wrist:", (round(wrist[0], 3), round(wrist[1], 3)))
print("Pick wrist error:", round(error, 3))
print("Pick accuracy passed:", error < 1)

# Case 4 place accuracy
elbow, wrist = forward_kinematics(place_angles[0], place_angles[1])
error = hypot(wrist[0] - 220, wrist[1] - 140)

print("Actual place wrist:", (round(wrist[0], 3), round(wrist[1], 3)))
print("Place wrist error:", round(error, 3))
print("Place accuracy passed:", error < 1)

# Case 4 - elbow continuity verification section
print("\n===== CASE 4: ELBOW CONTINUITY =====")
no_elbow_flip = pick_angles[1] > 0 and place_angles[1] > 0
print("Pick θ2", pick_angles[1])
print("Place θ2", place_angles[1])
print("No elbow flip:", no_elbow_flip)
