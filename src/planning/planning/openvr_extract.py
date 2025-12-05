
# import openvr
# import time
# import math

# # -------------------------------
# # Quaternion → Euler Conversion
# # -------------------------------
# def quaternion_to_euler(w, x, y, z):
#     # Roll (x-axis rotation)
#     t0 = +2.0 * (w * x + y * z)
#     t1 = +1.0 - 2.0 * (x * x + y * y)
#     roll = math.atan2(t0, t1)

#     # Pitch (y-axis rotation)
#     t2 = +2.0 * (w * y - z * x)
#     t2 = +1.0 if t2 > +1.0 else t2
#     t2 = -1.0 if t2 < -1.0 else t2
#     pitch = math.asin(t2)

#     # Yaw (z-axis rotation)
#     t3 = +2.0 * (w * z + x * y)
#     t4 = +1.0 - 2.0 * (y * y + z * z)
#     yaw = math.atan2(t3, t4)

#     return roll, pitch, yaw

# # -------------------------------
# # Convert OpenVR 3×4 matrix → quaternion
# # -------------------------------
# def matrix_to_quaternion(m):
#     # 3x4 matrix → full 3x3 rotation part
#     r00, r01, r02 = m[0][0], m[0][1], m[0][2]
#     r10, r11, r12 = m[1][0], m[1][1], m[1][2]
#     r20, r21, r22 = m[2][0], m[2][1], m[2][2]

#     tr = r00 + r11 + r22

#     if tr > 0:
#         S = math.sqrt(tr + 1.0) * 2
#         w = 0.25 * S
#         x = (r21 - r12) / S
#         y = (r02 - r20) / S
#         z = (r10 - r01) / S
#     elif (r00 > r11) and (r00 > r22):
#         S = math.sqrt(1.0 + r00 - r11 - r22) * 2
#         w = (r21 - r12) / S
#         x = 0.25 * S
#         y = (r01 + r10) / S
#         z = (r02 + r20) / S
#     elif r11 > r22:
#         S = math.sqrt(1.0 + r11 - r00 - r22) * 2
#         w = (r02 - r20) / S
#         x = (r01 + r10) / S
#         y = 0.25 * S
#         z = (r12 + r21) / S
#     else:
#         S = math.sqrt(1.0 + r22 - r00 - r11) * 2
#         w = (r10 - r01) / S
#         x = (r02 + r20) / S
#         y = (r12 + r21) / S
#         z = 0.25 * S

#     return w, x, y, z

# # -------------------------------
# # Initialize OpenVR
# # -------------------------------
# openvr.init(openvr.VRApplication_Background)
# vr = openvr.VRSystem()

# print("Streaming controller poses + buttons...\n")

# while True:
#     poses = vr.getDeviceToAbsoluteTrackingPose(
#         openvr.TrackingUniverseStanding,
#         0,
#         openvr.k_unMaxTrackedDeviceCount
#     )

#     # Check all OpenVR devices
#     for i in range(openvr.k_unMaxTrackedDeviceCount):
#         device_class = vr.getTrackedDeviceClass(i)

#         if device_class == openvr.TrackedDeviceClass_Controller:
#             pose = poses[i]

#             if pose.bPoseIsValid:
#                 m = pose.mDeviceToAbsoluteTracking

#                 # Extract position (last column of matrix)
#                 x = m[0][3]
#                 y = m[1][3]
#                 z = m[2][3]

#                 # Extract quaternion
#                 w, qx, qy, qz = matrix_to_quaternion(m)

#                 # Extract Euler angles (roll, pitch, yaw)
#                 roll, pitch, yaw = quaternion_to_euler(w, qx, qy, qz)

            
#                 # state_raw = vr.getControllerState(i)
#                 # result, controller_state = vr.getControllerState(i)
                
#                 # print("controller state ", controller_state)
#                 # # state = controller_state[0]
#                 # # type(controller_state)

#                 # ulPressed = controller_state.ulButtonPressed # ulButtonPressed

#                 # # Axes
#                 # joystick_x = controller_state.rAxis[0].x
#                 # joystick_y = controller_state.rAxis[0].y
#                 # trigger_value = controller_state.rAxis[1].x    # rAxis[1].x

#                 # # Buttons
#                 # TRIGGER_MASK = 1 << openvr.k_EButton_SteamVR_Trigger      # usually 33
#                 # GRIP_MASK    = 1 << openvr.k_EButton_Grip                 # 2
#                 # # A/X button mapping depends on controller; often ApplicationMenu = 1
#                 # A_MASK       = 1 << openvr.k_EButton_ApplicationMenuulButtonPressed

#                 # trigger_button = bool(ulPressed & TRIGGER_MASK)
#                 # grip_button = bool(ulPressed & GRIP_MASK)

#                 # # trigger_button = bool(ulPressed & openvr.ButtonMaskFromId(openvr.k_EButton_SteamVR_Trigger))
#                 # # grip_button = bool(ulPressed & openvr.ButtonMaskFromId(openvr.k_EButton_Grip))
#                 # # a_button = bool(ulPressed & openvr.ButtonMaskFromId(openvr.k_EButton_A))

#                 # # ANALOG TRIGGER / GRIP (Quest 3 mapping)
#                 # trigger_value = controller_state.rAxis[1].x      # trigger 0-1
#                 # grip_value    = controller_state.rAxis[2].x      # grip 0-1

#                 # trigger_pressed = trigger_value > 0.5
#                 # grip_pressed    = grip_value > 0.5

               

#                 print(f"\nController {i}:")
#                 print(f"  Pos: ({x:.3f}, {y:.3f}, {z:.3f})")
#                 print(f"  Roll/Pitch/Yaw: ({roll:.3f}, {pitch:.3f}, {yaw:.3f})")
#                 # print(f"Trigger={trigger_value:.2f}, Pressed={trigger_pressed}")
#                 # print(f"Grip={grip_value:.2f}, Pressed={grip_pressed}")
#                 # print(f"  Trigger = {trigger_value:.2f}, Pressed={trigger_button}")
#                 # print(f"  Grip = {grip_button}")
#                 # # print(f"  A Button = {a_button}")
#                 # if result:

#     time.sleep(0.02)   # 50 Hz update

import openvr
import time
import math

# -------------------------------
# Quaternion → Euler Conversion
# -------------------------------
def quaternion_to_euler(w, x, y, z):
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch = math.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)

    return roll, pitch, yaw

# -------------------------------
# Convert OpenVR 3×4 matrix → quaternion
# -------------------------------
def matrix_to_quaternion(m):
    r00, r01, r02 = m[0][0], m[0][1], m[0][2]
    r10, r11, r12 = m[1][0], m[1][1], m[1][2]
    r20, r21, r22 = m[2][0], m[2][1], m[2][2]

    tr = r00 + r11 + r22

    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        w = 0.25 * S
        x = (r21 - r12) / S
        y = (r02 - r20) / S
        z = (r10 - r01) / S
    elif (r00 > r11) and (r00 > r22):
        S = math.sqrt(1.0 + r00 - r11 - r22) * 2
        w = (r21 - r12) / S
        x = 0.25 * S
        y = (r01 + r10) / S
        z = (r02 + r20) / S
    elif r11 > r22:
        S = math.sqrt(1.0 + r11 - r00 - r22) * 2
        w = (r02 - r20) / S
        x = (r01 + r10) / S
        y = 0.25 * S
        z = (r12 + r21) / S
    else:
        S = math.sqrt(1.0 + r22 - r00 - r11) * 2
        w = (r10 - r01) / S
        x = (r02 + r20) / S
        y = (r12 + r21) / S
        z = 0.25 * S

    return w, x, y, z

# -------------------------------
# Initialize OpenVR
# -------------------------------

# For debugging buttons, you can also try VRApplication_Scene
openvr.init(openvr.VRApplication_Background)
vr = openvr.VRSystem()

def find_right_controller_index():
    """Return the tracked device index for the right-hand controller, or None."""
    for i in range(openvr.k_unMaxTrackedDeviceCount):
        device_class = vr.getTrackedDeviceClass(i)
        if device_class != openvr.TrackedDeviceClass_Controller:
            continue
        role = vr.getControllerRoleForTrackedDeviceIndex(i)
        if role == openvr.TrackedControllerRole_RightHand:
            return i
    return None

right_idx = find_right_controller_index()
if right_idx is None:
    print("Right-hand controller not found. Is it turned on and paired?")
    openvr.shutdown()
    raise SystemExit

print(f"Using right-hand controller index: {right_idx}")
print("Streaming controller pose + buttons...\n")

try:
    while True:
        # ---- Pose ----
        poses = vr.getDeviceToAbsoluteTrackingPose(
            openvr.TrackingUniverseStanding,
            0,
            openvr.k_unMaxTrackedDeviceCount
        )
        pose = poses[right_idx]

        if pose.bPoseIsValid:
            m = pose.mDeviceToAbsoluteTracking

            x = m[0][3]
            y = m[1][3]
            z = m[2][3]

            w, qx, qy, qz = matrix_to_quaternion(m)
            roll, pitch, yaw = quaternion_to_euler(w, qx, qy, qz)
        else:
            x = y = z = roll = pitch = yaw = float('nan')

        # ---- Buttons / axes ----
        result, state = vr.getControllerState(right_idx)
        trigger_val = 0.0
        grip_val = 0.0
        trigger_pressed = False
        grip_pressed = False

        if result:
            # Analog axes:
            # NOTE: check len(state.rAxis) before indexing
            num_axes = len(state.rAxis)

            if num_axes > 1:
                trigger_val = state.rAxis[1].x
            if num_axes > 2:
                grip_val = state.rAxis[2].x

            trigger_pressed = trigger_val > 0.5
            grip_pressed = grip_val > 0.5

            # Digital button bits (optional, but good for debugging)
            TRIGGER_MASK = 1 << openvr.k_EButton_SteamVR_Trigger
            GRIP_MASK    = 1 << openvr.k_EButton_Grip

            trigger_button = bool(state.ulButtonPressed & TRIGGER_MASK)
            grip_button    = bool(state.ulButtonPressed & GRIP_MASK)

        print(f"\nRight Controller {right_idx}:")
        print(f"  Pos: ({x:.3f}, {y:.3f}, {z:.3f})")
        print(f"  RPY: ({roll:.3f}, {pitch:.3f}, {yaw:.3f})")
        print(f"  Trigger axis={trigger_val:.2f}, pressed={trigger_pressed}")
        print(f"  Grip axis   ={grip_val:.2f}, pressed={grip_pressed}")

        # If you want to see digital buttons too:
        # print(f"  Digital trigger_pressed={trigger_button}, grip_pressed={grip_button}")

        time.sleep(0.05)

finally:
    openvr.shutdown()
