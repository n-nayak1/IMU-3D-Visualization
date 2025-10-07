import time, serial
from vpython import *

# init serial
PORT = "/dev/tty.usbmodem21301"
BAUD = 115200
ser = serial.Serial(PORT, BAUD, timeout=1)
time.sleep(2)

# init vpython
scene.title = "IMU Orientation (latest frame only)"
scene.width, scene.height = 800, 600
scene.background = color.white
scene.range = 5

# move the camera view
scene.forward = vector(1, 0, 0)   # look from the right side
scene.up = vector(0, 1, 0)

# init scene
board = box(length=2, height=0.2, width=3, color=color.cyan)
x_axis = arrow(axis=vector(1,0,0), color=color.red)
y_axis = arrow(axis=vector(0,1,0), color=color.green)
z_axis = arrow(axis=vector(0,0,1), color=color.blue)

# import trig funcs
from math import sin, cos, radians

def euler_to_quat(yaw, pitch, roll):
    from math import sin, cos, radians
    cy, sy = cos(radians(roll)/2), sin(radians(roll)/2)
    cp, sp = cos(radians(pitch)/2), sin(radians(pitch)/2)    
    cr, sr = cos(radians(yaw)/2), sin(radians(yaw)/2)
    q0 = cr*cp*cy + sr*sp*sy
    q1 = sr*cp*cy - cr*sp*sy
    q2 = cr*sp*cy + sr*cp*sy
    q3 = cr*cp*sy - sr*sp*cy
    return q0, q1, q2, q3

def quat_to_axes(q0, q1, q2, q3):
    # convert quaternion to rotation matrix columns
    R11 = 1 - 2*(q2*q2 + q3*q3)
    R12 = 2*(q1*q2 - q0*q3)
    R13 = 2*(q1*q3 + q0*q2)
    R21 = 2*(q1*q2 + q0*q3)
    R22 = 1 - 2*(q1*q1 + q3*q3)
    R23 = 2*(q2*q3 - q0*q1)
    R31 = 2*(q1*q3 - q0*q2)
    R32 = 2*(q2*q3 + q0*q1)
    R33 = 1 - 2*(q1*q1 + q2*q2)
    axis = vector(R13, R23, R33)
    up    = vector(R12, R22, R32)
    return axis, up

# main
print("Streaming latest frame...\n") # does not go through every received value in buffer
                                     # rather, only looks at last received value

while True:
    rate(60)

    # only keep newest line
    while ser.in_waiting:
        latest_line = ser.readline().decode("utf-8", errors="ignore").strip()

    if not latest_line or not latest_line.startswith("Orientation:"):
        continue

    try:
        _, y, p, r = latest_line.split()
        yaw, pitch, roll = float(y), float(p), float(r)
    except ValueError:
        continue

    # print angles
    print(f"Processing: yaw={yaw:.2f}, pitch={pitch:.2f}, roll={roll:.2f}")

    # update orientation
    q0, q1, q2, q3 = euler_to_quat(pitch, yaw, roll)
    axis, up = quat_to_axes(q0, q1, q2, q3)
    board.axis = axis
    board.up = up
