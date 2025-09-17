# ====================================================================================================
#   ROBOT CONTROL + PLC INTERFACE SCRIPT
#   - Connects to a Mecademic Meca500 robot
#   - Communicates with Beckhoff TwinCAT PLC using ADS (pyads)
#   - Provides helper functions for point-to-point and circular motions
#   - Implements continuous monitoring of robot status and position to send to PLC
#   - Executes sequences of movements when triggered from PLC
# ====================================================================================================


# -------------------------------
#   COORDINATE DEFINITIONS
# -------------------------------
# Dictionary of reference points in robot’s workspace.
# Each entry = (X, Y, Z, RX, RY, RZ) in mm/deg (Cartesian + orientation).
coordinates = {#             x      y     z        rx      ry     rz
    "laser block":       (43.512, -1.5, 83.3, -150.000, -0.000, 0.000),   # between the slots of the laser output block
    "above laser block": (43.512, -31.8, 135.661524, -150, 0, 0),         # above the laser output block
    "above drop point":  (15.000, -190, 110, -180.000, -0.000, -180),          # above the drop location
    "drop point":        (15.000, -190, 60, -180.000, -0.000, -180),           # drop location
    "above circle1":     (54, -106, 110, -180.000, -0.000, 0.000),        # approach above circle 1
    "circle center 1":   (46.5, -106.15, 40.95, -180.000, -0.000, 0.000),   # circle path center 1, calibrated 9/11/2025 by Andrew
    "circle center 2":   (44, -105.05, 41, -180.000, -0.000, -180),          # circle path center 2
    "wheel offset position": (45, -105.05, 41, -180.000, -0.000, 0)       # use gripper as bump stop for wheel in collet
}


# -------------------------------
#   DEFAULT VALUES
# -------------------------------
# Default values for parameters when variables from Beckhoff can't be found
default_pin_length   = 29.5
default_wheel_radius = 11.5
default_num_circles  = 1
default_circle_speed = 20
default_move_speed   = 5000



# -------------------------------
#   IMPORTS
# -------------------------------
import math, time, threading  # Math, timing, and multithreading
import mecademicpy.robot as mdr   # Mecademic robot Python API


# ====================================================================================================
#   HELPER FUNCTIONS
# ====================================================================================================
def move_to_point(point_name: str, speed=200, waitIdle=True, dx=0, dy=0, dz=0, drx=0, dry=0, drz=0):
    """
    Move robot linearly to a predefined point (with optional offsets).
    - speed: linear speed (mm/s)
    - waitIdle: wait for motion to finish
    - dx/dy/dz/drx/dry/drz: positional/orientation offsets
    """
    robot.SetCartLinVel(speed)     # set linear velocity
    robot.SetCartAngVel(1000)      # set angular velocity
    if point_name not in coordinates:
        raise ValueError(f"Point '{point_name}' not found in coordinates.")

    x, y, z, rx, ry, rz = coordinates[point_name]
    robot.MoveLin(x+dx, y+dy, z+dz, rx+drx, ry+dry, rz+drz)
    if waitIdle:
        robot.WaitIdle()


def move_to_point_fast(point_name: str, speed=200, waitIdle=True, dx=0, dy=0, dz=0, drx=0, dry=0, drz=0):
    """
    Move robot quickly to a predefined point using joint-space motion.
    - speed: joint velocity (deg/s)
    - waitIdle: wait for motion to finish
    - dx/dy/dz/drx/dry/drz: offsets
    """
    robot.SetJointVel(150)   # faster joint motion
    if point_name not in coordinates:
        raise ValueError(f"Point '{point_name}' not found in coordinates.")

    x, y, z, rx, ry, rz = coordinates[point_name]
    robot.MovePose(x+dx, y+dy, z+dz, rx+drx, ry+dry, rz+drz)
    if waitIdle:
        robot.WaitIdle()


def move_circle(center: str, radius, dx=0, dy=0, dz=0, rz=0,
                moveSpeed=500, circleSpeed=80, steps=200):
    """
    Move robot in a circular path in the YZ plane.
    - center: name of circle center (from coordinates dict)
    - radius: circle radius (mm)
    - moveSpeed: approach speed
    - circleSpeed: speed while tracing circle
    - steps: number of interpolation steps
    """
    robot.SetCartAngVel(1000)
    robot.SetCartLinVel(moveSpeed)

    if center not in coordinates:
        raise ValueError("Center point not found in coordinates.")

    cx, cy, cz, crx, cry, crz = coordinates[center]

    # Move to initial circle start point
    robot.MoveLin(cx+dx, cy+dy, cz+radius+dz, crx, cry, rz)

    # Set slower speed for circle tracing
    robot.SetCartLinVel(circleSpeed)

    # Interpolate circular path
    for step in range(steps + 1):  # +1 to end back at start
        angle = (2 * math.pi * step / steps)  # full 360° sweep
        z = cz + radius * math.cos(angle)
        y = cy + radius * math.sin(angle)
        robot.MoveLin(cx+dx, y+dy, z+dz, crx, cry, rz)

    # Reset to original speeds
    robot.SetCartAngVel(1000)
    robot.SetCartLinVel(moveSpeed)


def get_coord(point_name: str):
    """
    Return coordinates of a predefined point as a list.
    """
    if point_name not in coordinates:
        raise ValueError(f"Point '{point_name}' not found in coordinates.")
    return list(coordinates[point_name])


# ====================================================================================================
#   MONITORING FUNCTION
# ====================================================================================================

def monitor_robot(robot, plc):
    """
    Continuously monitor robot status and push updates to PLC variables.
    Runs in a background thread.
    Updates include:
      - Connection status
      - Activation, homing, errors, pauses
      - Gripper status
      - Cartesian position
    """
    while True:
        try:
            if robot.IsConnected():
                # Notify PLC robot is connected
                plc.write_by_name("IO_Robot.robot_connect", True, pyads.PLCTYPE_BOOL)

                # --- Robot status flags ---
                try:
                    status = robot.GetStatusRobot()
                    plc.write_by_name("IO_Robot.robot_activate", status.activation_state, pyads.PLCTYPE_BOOL)
                    plc.write_by_name("IO_Robot.robot_homed", status.homing_state, pyads.PLCTYPE_BOOL)
                    plc.write_by_name("IO_Robot.robot_simMode", status.simulation_mode, pyads.PLCTYPE_BOOL)
                    plc.write_by_name("IO_Robot.robot_error", status.error_status, pyads.PLCTYPE_BOOL)
                    plc.write_by_name("IO_Robot.robot_paused", status.pause_motion_status, pyads.PLCTYPE_BOOL)
                    plc.write_by_name("IO_Robot.robot_eob", status.end_of_block_status, pyads.PLCTYPE_BOOL)
                    plc.write_by_name("IO_Robot.robot_brakes", status.brakes_engaged, pyads.PLCTYPE_BOOL)
                    plc.write_by_name("IO_Robot.robot_error_code", status.error_code, pyads.PLCTYPE_LREAL)
                except Exception as e:
                    print("Status Error:", e)
                    time.sleep(1)

                # --- Gripper status ---
                try:
                    g_status = robot.GetRtGripperState()
                    plc.write_by_name("IO_Robot.robot_gripper_open", g_status.opened, pyads.PLCTYPE_BOOL)
                    plc.write_by_name("IO_Robot.robot_gripper_closed", g_status.closed, pyads.PLCTYPE_BOOL)
                    plc.write_by_name("IO_Robot.robot_gripper_target_reached", g_status.target_pos_reached, pyads.PLCTYPE_BOOL)
                except Exception as e:
                    print("Gripper Status Error:", e)
                    time.sleep(1)

                # --- Cartesian position feedback ---
                try:
                    cart = robot.GetRtTargetCartPos()
                    plc.write_by_name("IO_Robot.robot_x",  cart[0], pyads.PLCTYPE_LREAL)
                    plc.write_by_name("IO_Robot.robot_y",  cart[1], pyads.PLCTYPE_LREAL)
                    plc.write_by_name("IO_Robot.robot_z",  cart[2], pyads.PLCTYPE_LREAL)
                    plc.write_by_name("IO_Robot.robot_rx", cart[3], pyads.PLCTYPE_LREAL)
                    plc.write_by_name("IO_Robot.robot_ry", cart[4], pyads.PLCTYPE_LREAL)
                    plc.write_by_name("IO_Robot.robot_rz", cart[5], pyads.PLCTYPE_LREAL)
                except Exception as e:
                    print("Position Error:", e)
                    time.sleep(1)

            else:
                # Robot not connected → update PLC
                plc.write_by_name("IO_Robot.robot_connect", False, pyads.PLCTYPE_BOOL)

        except Exception as e:
            print("Monitor error:", e)

        time.sleep(0.1)  # Limit update rate


# ====================================================================================================
#   COMMAND FUNCTIONS
# ====================================================================================================

def moveLin():
    """
    Move robot to coordinates provided directly by PLC tags (absolute Cartesian).
    """
    try:
        targetX  = plc.read_by_name("IO_Robot.targetX")
        targetY  = plc.read_by_name("IO_Robot.targetY")
        targetZ  = plc.read_by_name("IO_Robot.targetZ")
        targetRX = plc.read_by_name("IO_Robot.targetRX")
        targetRY = plc.read_by_name("IO_Robot.targetRY")
        targetRZ = plc.read_by_name("IO_Robot.targetRZ")
        robot.MoveLin(targetX, targetY, targetZ, targetRX, targetRY, targetRZ)
    except Exception as e:
        print("Error moveLinear:", e)


def run():
    """
    Main pick-and-place + circle-drawing routine.
    - Picks part at laser block
    - Draws multiple circles around a wheel
    - Drops part at drop point
    """
    # --- Read parameters from PLC ---
    try:
        pin_length   = plc.read_by_name("MAIN.pin_length", pyads.PLCTYPE_LREAL)
        wheel_radius = plc.read_by_name("MAIN.wheel_radius", pyads.PLCTYPE_LREAL)
        num_circles  = plc.read_by_name("MAIN.num_circles", pyads.PLCTYPE_LREAL)
        circle_speed = plc.read_by_name("MAIN.circle_speed", pyads.PLCTYPE_LREAL)
        move_speed   = plc.read_by_name("MAIN.move_speed", pyads.PLCTYPE_LREAL)
    except Exception as e:
        pin_length   = default_pin_length
        wheel_radius = default_wheel_radius
        num_circles  = default_num_circles
        circle_speed = default_circle_speed
        move_speed   = default_move_speed
        print("Error reading PLC vars:", e)

    robot.SetWrf(150.0, -191.78, 0.0, 0.0, 0.0, -180.0)   # Work reference frame
    robot.SetTrf(0.0, 0.0, 107.543, 0.0, 0.0, 0.0)        # Tool reference frame


    # --- Setup motion parameters ---
    start = time.time()
    robot.SetCartAcc(50)
    robot.SetJointAcc(50)
    robot.SetJointVelLimit(150)
    robot.SetGripperRange(0, 2)
    robot.GripperOpen()

    # --- Move to pickup ---
    if get_coord("laser block") != robot.GetRtTargetCartPos():
        move_to_point("above laser block", speed=move_speed)
    move_to_point("laser block", speed=50)
    robot.SetGripperForce(100)
    robot.GripperClose()
    robot.WaitGripperMoveCompletion()
    robot.Delay(0.1)

    # --- Lift part ---
    robot.MoveLinRelWrf(0,0,10,0,0,0)
    robot.WaitIdle()
    move_to_point("above laser block", speed=move_speed)

    # --- Draw first set of circles ---
    move_to_point_fast("above circle1", dx=-pin_length/2-1.5)
    for i in range(int(num_circles)):
        move_circle("circle center 1", wheel_radius, dx=-pin_length/2+1.5,
                    rz=0, circleSpeed=circle_speed, moveSpeed=move_speed)

    # --- Move to second circle and draw ---
    move_to_point("circle center 2", speed=move_speed,
                  dx=-pin_length/2+1.5, dz=wheel_radius+20, drz=90, waitIdle=False)
    move_to_point("circle center 2", speed=move_speed,
                  dx=-pin_length/2+1.5, dz=wheel_radius)
    for i in range(int(num_circles)):
        move_circle("circle center 2", wheel_radius, dx=-pin_length/2+1.5,
                    rz=180, circleSpeed=circle_speed, moveSpeed=move_speed)

    # # --- Drop part ---
    move_to_point("above circle1", speed=move_speed, drz=180, waitIdle=False)
    move_to_point("above drop point", speed=move_speed)
    
    move_to_point("drop point", speed=move_speed, waitIdle=False)
    robot.GripperOpen()

    robot.SetCartAcc(600)
    robot.SetJointAcc(150)
    move_to_point("drop point", dx=-5, speed=move_speed)
    move_to_point("drop point", speed=move_speed)
    move_to_point("drop point", dx=-5, speed=move_speed)

    robot.SetCartAcc(50)
    robot.SetJointAcc(50)
    robot.MoveLinRelWrf(0,0,20,0,0,0)

    # --- Return to safe position ---
    robot.WaitIdle()
    robot.SetJointVel(150)
    robot.MoveJoints(-33.770637, 1.589578, 7.083353, -27.043174, 66.087065, 334.017205)

    # Report cycle time
    end = time.time()
    print(f"Time taken: {end-start:.2f} seconds")


def connect(address: str = "192.168.0.100"):
    """
    Connect to the robot only if not already connected.
    - address: IP address of the robot
    """
    if not robot.IsConnected():
        try:
            robot.Connect(address=address, disconnect_on_exception=False)
            robot.SetWrf(150.0, -191.78, 0.0, 0.0, 0.0, -180.0)   # Work reference frame
            robot.SetTrf(0.0, 0.0, 107.543, 0.0, 0.0, 0.0)        # Tool reference frame
            print(f"Robot connected to {address}.")
        except Exception as e:
            print(f"Failed to connect to robot at {address}: {e}")


def connect_robot(address: str = "192.168.0.100"):
    """
    Full connection sequence:
    - Ensure connected
    - Reset errors
    - Activate robot
    """
    connect(address)
    robot.ResetError()
    robot.WaitErrorReset()
    robot.ActivateRobot()
    robot.WaitActivated()
    robot.Home()
    robot.WaitHomed()
    robot.SetWrf(150.0, -191.78, 0.0, 0.0, 0.0, -180.0)   # Work reference frame
    robot.SetTrf(0.0, 0.0, 107.543, 0.0, 0.0, 0.0)        # Tool reference frame

def printHI():
    print("hidddd")

def setJointLimits():
    robot.SetJointLimits(6,  -10,  450)
    robot.SetJointLimits(1, -60, 15)


# ====================================================================================================
#   MAIN LOOP
# ====================================================================================================

robot = mdr.Robot()

try:
    import pyads                  # For TwinCAT PLC communication

    # PLC connection settings
    PLC_AMS_ID = "127.0.0.1.1.1"   # Local AMS Net ID
    PLC_PORT   = 851               # Default TwinCAT runtime port

    # Connect to PLC and listen for commands
    print("Trying PLC Connection")
    with pyads.Connection(PLC_AMS_ID, PLC_PORT) as plc:
        print("Connected to PLC. Waiting for commands...")

        # Start background monitoring
        threading.Thread(target=monitor_robot, args=(robot, plc), daemon=True).start()

        # Command loop
        while True:
            try:
                # Read PLC command string
                cmd = plc.read_by_name("IO_Robot.sPythonCmd", pyads.PLCTYPE_STRING)
                plc.write_by_name("IO_Robot.sPythonCmd", "", pyads.PLCTYPE_STRING)  # Clear after reading

                if cmd:
                    print(f"Received command: {cmd}")

                    # --- Robot connection commands ---
                    if cmd == "connect":
                        connect()

                    elif cmd == "connect robot":
                        connect_robot()

                    elif cmd == "disconnect":
                        robot.Disconnect()

                    elif cmd == "disconnect robot":
                        robot.DeactivateRobot()
                        robot.WaitDeactivated()
                        robot.Disconnect()

                    elif cmd == "clear errors":
                        robot.ResetError()

                    elif cmd == "activate":
                        robot.ActivateRobot()

                    elif cmd == "activate and home":
                        robot.ActivateAndHome()
                        robot.WaitHomed()

                    elif cmd == "deactivate":
                        robot.DeactivateRobot()

                    elif cmd == "resume motion":
                        robot.ResumeMotion()

                    # --- Motion commands ---
                    elif cmd == "moveLin":
                        moveLin()

                    elif cmd == "run":
                        connect_robot()
                        run()

                    elif cmd == "pickup position":
                        move_to_point("above laser block")
                        move_to_point("laser block")

                    elif cmd == "above pickup position":
                        move_to_point("above laser block")

                    # --- Gripper commands ---
                    elif cmd == "open gripper":
                        robot.GripperOpen()

                    elif cmd == "close gripper":
                        robot.GripperClose()

                    # --- Debug ---
                    elif cmd == "print hi":
                        print("hi")

                time.sleep(0.1)  # Avoid hammering the PLC

            except Exception as e:
                print("Error:", e)
                time.sleep(1)
except Exception as e:
    print("Error:", e)
    time.sleep(1)
