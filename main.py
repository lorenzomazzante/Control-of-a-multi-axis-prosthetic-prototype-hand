# SPDX-License-Identifier: Apache-2.0 AND MIT
#
# Servo control adapted from AmazingHand by Pollen Robotics.
# Hand tracking adapted from Hand Tracker by Florian Trautweiler.
# Copyright (c) 2024 Florian Trautweiler (MIT-licensed portions).
#
# Modified for individual finger flexion estimation
# and robotic hand control.
#
# See LICENSE and THIRD_PARTY_NOTICES.md.

import time

import cv2
import mediapipe.python.solutions.hands as mp_hands
import mediapipe.python.solutions.drawing_utils as mp_drawing
import numpy as np
from rustypot import Scs0009PyController

# AmazingHand settings (from AmazingHand_Demo_V1.py)
SERIAL_PORT = "COM6"
BAUDRATE = 1_000_000
MOTOR_SPEED = 3
MIDDLE_POS = [-2, 10, -4, 1, -10, 1, -8, 3]

FINGERS = {
    "Thumb": (2, 3, 4),
    "Index": (5, 6, 7),
    "Middle": (9, 10, 11),
    "Ring": (13, 14, 15),
}

MOTORS = {
    "Thumb": ((7, 8), (6, 7)),
    "Index": ((5, 6), (0, 1)),
    "Middle": ((3, 4), (2, 3)),
    "Ring": ((1, 2), (4, 5)),
}


def calculate_angle(a, b, c):
    """Calculate angle ABC in degrees using 2D coordinates."""
    a = np.array([a.x, a.y])
    b = np.array([b.x, b.y])
    c = np.array([c.x, c.y])

    ba = a - b
    bc = c - b
    norm = np.linalg.norm(ba) * np.linalg.norm(bc)
    if norm < 1e-8:
        return 180.0

    cosine = np.clip(np.dot(ba, bc) / norm, -1.0, 1.0)
    return float(np.degrees(np.arccos(cosine)))


def calculate_flexion(angle):
    """Convert angle to a flexion percentage from 0 to 100."""
    return float(np.clip((170 - angle) / (170 - 90) * 100, 0, 100))


def move_finger(controller, finger_name, flexion):
    """Move one robotic finger between open/closed positions."""
    motor_ids, calibration_indices = MOTORS[finger_name]
    fraction = flexion / 100.0

    # OpenHand: (-35, +35), CloseHand: (+90, -90)
    angle_1 = -35 + fraction * (90 - (-35))
    angle_2 = 35 + fraction * (-90 - 35)

    for motor_id in motor_ids:
        controller.write_goal_speed(motor_id, MOTOR_SPEED)
        time.sleep(0.0002)

    controller.write_goal_position(
        motor_ids[0], float(np.deg2rad(MIDDLE_POS[calibration_indices[0]] + angle_1))
    )
    controller.write_goal_position(
        motor_ids[1], float(np.deg2rad(MIDDLE_POS[calibration_indices[1]] + angle_2))
    )
    time.sleep(0.005)

#Computer vision and hand tracking with mediapipe (code adapted from: https://github.com/trflorian/hand-tracker?source=post_page-----e2bcdd0feace------------------------------------------)

def main():
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        raise RuntimeError("Could not open camera")

    controller = None
    try:
        controller = Scs0009PyController(
            serial_port=SERIAL_PORT,
            baudrate=BAUDRATE,
            timeout=0.5,
        )
        for motor_id in range(1, 9):
            controller.write_torque_enable(motor_id, 1)

        with mp_hands.Hands(
            model_complexity=1, #defines wheteher a simple (0) or a more complex model (1) should be used
            max_num_hands=1, #maximum number of hands to detect
            min_detection_confidence=0.5,
            min_tracking_confidence=0.5,
        ) as hands:
            while cap.isOpened(): #whilethe camera is open, read the frames and process them
                success, frame = cap.read()
                if not success:
                    break

                frame = cv2.flip(frame, 1) # We read the most recent frame from the video
                frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB) # we convert the frame to RGB
                results = hands.process(frame_rgb) 

                panel = np.zeros((340, 350, 3), dtype=np.uint8)
                cv2.putText(panel, "FINGER FLEXION", (15, 35),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

                if results.multi_hand_landmarks:
                    hand = results.multi_hand_landmarks[0]
                    landmarks = hand.landmark
                    mp_drawing.draw_landmarks(frame, hand, mp_hands.HAND_CONNECTIONS)

                    for i, (finger_name, points) in enumerate(FINGERS.items()):
                        a, b, c = points
                        angle = calculate_angle(landmarks[a], landmarks[b], landmarks[c])
                        flexion = calculate_flexion(angle)
                        move_finger(controller, finger_name, flexion)

                        y = 85 + i * 60
                        cv2.putText(panel, f"{finger_name}: {flexion:.0f}% ({angle:.0f} deg)",
                                    (15, y), cv2.FONT_HERSHEY_SIMPLEX,
                                    0.55, (255, 255, 255), 1)
                        cv2.rectangle(panel, (15, y + 10), (315, y + 26),
                                      (70, 70, 70), -1)
                        cv2.rectangle(panel, (15, y + 10),
                                      (15 + int(flexion * 3), y + 26),
                                      (0, 220, 100), -1)

                cv2.imshow("Hand Tracking", frame)
                cv2.imshow("Finger Flexion", panel)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    finally:
        if controller is not None:
            for motor_id in range(1, 9):
                try:
                    controller.write_torque_enable(motor_id, 2)
                except Exception as exc:
                    print(f"Could not disable torque for motor {motor_id}: {exc}")
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
