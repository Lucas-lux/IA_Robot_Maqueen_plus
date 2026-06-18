# groupe 1 Lucas et Hugo
import math
import time

import cv2
import numpy as np
import streamlit as st

from camera_util import open_camera
from serial_out import MicrobitSender, find_microbit_port

st.title("Détection ArUco + Balle")

MARKER_SIZE = st.sidebar.number_input("Taille marqueur (m)", value=0.05, format="%.3f")
DICT_NAME = st.sidebar.selectbox(
    "Dictionnaire",
    ["DICT_4X4_50", "DICT_5X5_50", "DICT_6X6_250"],
)
ROBOT_ARUCO_ID = st.sidebar.number_input("ID ArUco voiture", value=8, step=1)
FIELD_W = st.sidebar.number_input("Largeur terrain (m)", value=1.0, format="%.2f")
FIELD_H = st.sidebar.number_input("Hauteur terrain (m)", value=0.75, format="%.2f")
AUTO_NAVIGATE = st.sidebar.checkbox("Envoyer navigation vers la balle", value=True)
SEND_TO_MICROBIT = st.sidebar.checkbox("Envoyer à la micro:bit", value=True)
MICROBIT_PORT = st.sidebar.text_input("Port série", value=find_microbit_port() or "/dev/ttyACM0")


@st.cache_resource
def get_microbit(port):
    try:
        return MicrobitSender(port)
    except Exception:
        return None


@st.cache_resource
def get_camera():
    cap, _ = open_camera()
    return cap


@st.cache_resource
def get_detector(name):
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
    return cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())


def camera_matrix(frame):
    h, w = frame.shape[:2]
    f = w
    return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], dtype=np.float64)


def euler_degrees(rvec):
    R, _ = cv2.Rodrigues(rvec)
    sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy > 1e-6:
        x = np.arctan2(R[2, 1], R[2, 2])
        y = np.arctan2(-R[2, 0], sy)
        z = np.arctan2(R[1, 0], R[0, 0])
    else:
        x = np.arctan2(-R[1, 2], R[1, 1])
        y = np.arctan2(-R[2, 0], sy)
        z = 0.0
    return np.degrees([x, y, z])


def detect_ball(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array([140, 50, 50]), np.array([180, 255, 255]))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in contours:
        area = cv2.contourArea(c)
        if area < 50:
            continue
        peri = cv2.arcLength(c, True)
        if peri == 0:
            continue
        circularity = 4 * np.pi * area / (peri * peri)
        if circularity < 0.6:
            continue
        (x, y), r = cv2.minEnclosingCircle(c)
        if best is None or area > best[0]:
            best = (area, int(x), int(y), int(r))
    return best[1:] if best else None


def px_to_m(x, y, w, h):
    return (x - w / 2) * FIELD_W / w, (y - h / 2) * FIELD_H / h


def marker_center_angle(corner):
    pts = corner[0]
    cx = int(pts[:, 0].mean())
    cy = int(pts[:, 1].mean())
    dx = pts[1][0] - pts[0][0]
    dy = pts[1][1] - pts[0][1]
    return cx, cy, math.degrees(math.atan2(dy, dx))


if SEND_TO_MICROBIT and get_microbit(MICROBIT_PORT) is None:
    st.sidebar.warning("micro:bit non connectée sur ce port")

col_video, col_info = st.columns([3, 1])
with col_video:
    frame_placeholder = st.empty()
with col_info:
    st.subheader("Détections")
    info_placeholder = st.empty()


@st.fragment(run_every=0.1)
def video_loop():
    cap = get_camera()
    detector = get_detector(DICT_NAME)
    microbit = get_microbit(MICROBIT_PORT) if SEND_TO_MICROBIT else None

    if not cap.isOpened():
        frame_placeholder.error("Caméra non détectée")
        return

    ret, frame = cap.read()
    if not ret:
        frame_placeholder.warning("Flux interrompu — vérifie que la caméra n'est pas utilisée ailleurs")
        return

    half = MARKER_SIZE / 2
    obj_points = np.array(
        [[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]],
        dtype=np.float32,
    )

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    mtx = camera_matrix(frame)
    h, w = frame.shape[:2]
    cx, cy = w // 2, h // 2
    cv2.drawMarker(frame, (cx, cy), (200, 200, 200), cv2.MARKER_CROSS, 20, 1)
    lines = []
    serial_lines = []
    dist = np.zeros(5)
    robot_px = None

    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        for corner, marker_id in zip(corners, ids.flatten()):
            rcx, rcy, rangle = marker_center_angle(corner)
            if marker_id == ROBOT_ARUCO_ID:
                robot_px = (rcx, rcy, rangle)
                cv2.circle(frame, (rcx, rcy), 8, (255, 0, 0), 2)

            ok, rvec, tvec = cv2.solvePnP(
                obj_points, corner, mtx, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            if not ok:
                continue
            cv2.drawFrameAxes(frame, mtx, dist, rvec, tvec, MARKER_SIZE * 0.5)
            x, y, z = tvec.flatten()
            roll, pitch, yaw = euler_degrees(rvec)
            lines.append(
                f"**ID {marker_id}**\n"
                f"- Position (m) : x={x:.3f}, y={y:.3f}, z={z:.3f}\n"
                f"- Orientation (°) : roll={roll:.1f}, pitch={pitch:.1f}, yaw={yaw:.1f}"
            )

    ball = detect_ball(frame)
    if ball:
        bx, by, br = ball
        cv2.circle(frame, (bx, by), br, (0, 255, 0), 2)
        cv2.circle(frame, (bx, by), 3, (0, 255, 0), -1)
        lines.append(f"**Balle**\n- Position (px) : x={bx}, y={by}")
        if microbit:
            serial_lines.append(f"B,{bx},{by}")

    if AUTO_NAVIGATE and robot_px and ball:
        rcx, rcy, rangle = robot_px
        bx, by = ball[0], ball[1]
        rcx_m, rcy_m = px_to_m(rcx, rcy, w, h)
        bx_m, by_m = px_to_m(bx, by, w, h)
        dx = bx_m - rcx_m
        dy = by_m - rcy_m
        dist_m = math.hypot(dx, dy)
        angle_vers_balle = math.degrees(math.atan2(dy, dx))
        ecart_angle = (angle_vers_balle - rangle + 180) % 360 - 180
        cv2.line(frame, (rcx, rcy), (bx, by), (0, 255, 255), 2)
        lines.append(
            f"**Navigation**\n"
            f"- Voiture : ({rcx_m:.2f}, {rcy_m:.2f}) m, angle={rangle:.1f}°\n"
            f"- Balle : ({bx_m:.2f}, {by_m:.2f}) m\n"
            f"- Distance : {dist_m:.2f} m\n"
            f"- Angle vers balle : {angle_vers_balle:.1f}°\n"
            f"- Écart d'angle : {ecart_angle:.1f}°"
        )
        if microbit and time.time() - st.session_state.get("last_nav", 0) >= 0.12:
            # commande DIRECTE : tout est calcule ici (PC) a partir de la camera.
            # C,<ecart d'angle en deg>,<distance a la balle en m>
            serial_lines.append(f"C,{ecart_angle:.1f},{dist_m:.3f}")
            st.session_state.last_nav = time.time()

    if microbit:
        microbit.maybe_send(serial_lines)

    frame_placeholder.image(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB), channels="RGB")
    info_placeholder.markdown("\n\n".join(lines) if lines else "_Rien détecté_")


video_loop()
