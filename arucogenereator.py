import cv2
import numpy as np
import time
import requests
import math
import threading
from queue import Queue, Empty

# --- CONFIGURATION ---
CAMERA_URL = "http://10.200.223.248:4747/video"
FRAME_SKIP = 7
ANGLE_THRESHOLD_DEG = 45.0
ROBOT_SAFETY_RADIUS = 60 
DESTINATION_BOX_PADDING = 50
AVOID_REVERSE_DURATION = 1.5
AVOID_TURN_DURATION = 1.5
DESTINATION_WAIT_TIME = 3.0 # seconds to wait at each destination
ENABLE_VISUALS = True
PROCESSING_WIDTH = 800
PROCESSING_HEIGHT = 600

# --- SINGLE-ROBOT (Cart 2) DEFINITION ---
CART2 = {
    "id": 42, "name": "Cart 2", "ip": "10.200.223.110",
    "destinations": [44, 45],
    "start_point_id": 40,
    "depends_on": None,   # standalone script -> no dependency
    "state": {
        "last_sent_command": None, "status_text": "Initializing...", "status_color": (255, 255, 255),
        "mode": "NAVIGATING",   # start navigating immediately; change to "IDLE" if you want to wait
        "avoid_step": 0,
        "state_start_time": 0,
        "avoid_direction": "left",
        "current_dest_index": 0,
        "sensor_status": {"status": "unknown"}
    }
}

ROBOTS = [CART2]

# helpful name lookups
ID_NAMES = {
    44: "Destination",
    45: "Drop Off Point",
    40: "Cart 2 Start",
    42: "Cart 2"
}
TARGET_IDS = set(ID_NAMES.keys())

class VideoStream:
    def __init__(self, src=0):
        self.stream = cv2.VideoCapture(src)
        self.grabbed, self.frame = self.stream.read()
        self.stopped = False
        self.Q = Queue(maxsize=1)
    def start(self):
        threading.Thread(target=self.update, args=(), daemon=True).start()
        return self
    def update(self):
        while not self.stopped:
            if not self.stream.isOpened():
                self.stopped = True
                return
            (self.grabbed, self.frame) = self.stream.read()
            if not self.grabbed:
                self.stop()
                return
            if not self.Q.full():
                try: self.Q.get_nowait()
                except Empty: pass
                self.Q.put(self.frame)
    def read(self):
        try: return self.Q.get(timeout=1)
        except Empty: return None
    def stop(self):
        self.stopped = True
        self.stream.release()

def send_command(command, robot_config):
    # send HTTP GET only when command changes or is stop (ensures immediate stops)
    if command == "stop" or command != robot_config["state"]["last_sent_command"]:
        def _send():
            try:
                requests.get(f"http://{robot_config['ip']}/move?dir={command}&t={time.time()}", timeout=0.3)
            except requests.RequestException:
                pass
        threading.Thread(target=_send, daemon=True).start()
        print(f"Sent command '{command}' to {robot_config['name']} ({robot_config['ip']})")
        robot_config["state"]["last_sent_command"] = command

def poll_robot_statuses(robots_list):
    """Continuously poll robot /status endpoint in background so main loop isn't blocked."""
    while True:
        for robot in robots_list:
            try:
                response = requests.get(f"http://{robot['ip']}/status", timeout=0.5)
                if response.status_code == 200:
                    robot["state"]["sensor_status"] = response.json()
                else:
                    robot["state"]["sensor_status"] = {"status": "error", "triggered_by": "none"}
            except requests.RequestException:
                robot["state"]["sensor_status"] = {"status": "offline", "triggered_by": "none"}
        time.sleep(0.1)

def calculate_robot_command(robot, all_robots, marker_info, target_id):
    """
    Compute command for 'robot' to move toward 'target_id'.
    all_robots is still used for collision check (harmless when only one robot).
    Returns: (command, status_text, status_color, angle_deg_or_None)
    """
    robot_id = robot["id"]
    dest_id = target_id

    command = "stop"
    status_text = f"{robot['name']}: Searching..."
    status_color = (0, 0, 255)
    angle_deg = None

    if robot_id not in marker_info:
        return command, status_text, status_color, angle_deg

    cart_pos = marker_info[robot_id]["position"]

    # collision avoidance with other robots (if any)
    for other_robot in all_robots:
        if robot_id == other_robot["id"]:
            continue
        if other_robot["id"] in marker_info:
            dist = math.hypot(cart_pos[0] - marker_info[other_robot["id"]]["position"][0],
                              cart_pos[1] - marker_info[other_robot["id"]]["position"][1])
            if dist < ROBOT_SAFETY_RADIUS:
                return "stop", f"{robot['name']}: Avoiding Collision!", (0, 165, 255), None

    dest_name = ID_NAMES.get(dest_id, f"ID {dest_id}")
    if dest_id not in marker_info:
        return "stop", f"{robot['name']}: Searching for {dest_name}", (0, 255, 255), None

    dest_pos = marker_info[dest_id]["position"]
    dest_corners = marker_info[dest_id]["corners"]

    x_min = min(c[0] for c in dest_corners) - DESTINATION_BOX_PADDING
    x_max = max(c[0] for c in dest_corners) + DESTINATION_BOX_PADDING
    y_min = min(c[1] for c in dest_corners) - DESTINATION_BOX_PADDING
    y_max = max(c[1] for c in dest_corners) + DESTINATION_BOX_PADDING

    # if robot is inside destination box -> reached
    if x_min < cart_pos[0] < x_max and y_min < cart_pos[1] < y_max:
        return "stop", f"{robot['name']}: Reached {dest_name}", (0, 255, 0), None

    # estimate forward direction from marker corners (assumes corner order same as previous script)
    corners = marker_info[robot_id]["corners"]
    front_mid_x = (corners[0][0] + corners[1][0]) / 2
    front_mid_y = (corners[0][1] + corners[1][1]) / 2
    fwd_vec = (front_mid_x - cart_pos[0], front_mid_y - cart_pos[1])
    tgt_vec = (dest_pos[0] - cart_pos[0], dest_pos[1] - cart_pos[1])

    norm_fwd = np.linalg.norm(fwd_vec)
    norm_tgt = np.linalg.norm(tgt_vec)
    if norm_fwd > 0 and norm_tgt > 0:
        unit_fwd = fwd_vec / norm_fwd
        unit_tgt = tgt_vec / norm_tgt
        dot_product = np.clip(np.dot(unit_fwd, unit_tgt), -1.0, 1.0)
        angle_deg = math.degrees(math.acos(dot_product))
        cross_z = unit_fwd[0] * unit_tgt[1] - unit_fwd[1] * unit_tgt[0]

        if angle_deg < ANGLE_THRESHOLD_DEG:
            command = "forward"
            status_text = f"{robot['name']}: To {dest_name}"
            status_color = (255, 100, 100)
        else:
            turn_dir = "left" if cross_z > 0 else "right"
            command = turn_dir
            status_text = f"{robot['name']}: Turning to {dest_name}"
            status_color = (255, 0, 255)

    return command, status_text, status_color, angle_deg

def main():
    vs = VideoStream(CAMERA_URL).start()
    time.sleep(2.0)

    try:
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
        aruco_params = cv2.aruco.DetectorParameters()
        detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
    except AttributeError:
        print("❌ CRITICAL: Install 'opencv-contrib-python' (has cv2.aruco).")
        return

    print("Starting sensor polling thread...")
    status_thread = threading.Thread(target=poll_robot_statuses, args=(ROBOTS,), daemon=True)
    status_thread.start()

    print(f"🚀 Running standalone controller for {CART2['name']}. Press 'q' to quit.")

    frame_count = 0
    last_known_marker_info = {}
    marker_disappearance_counters = {}
    DISAPPEARANCE_THRESHOLD = 5

    while True:
        frame = vs.read()
        if frame is None:
            continue

        frame = cv2.resize(frame, (PROCESSING_WIDTH, PROCESSING_HEIGHT))
        frame_count += 1

        if frame_count % FRAME_SKIP == 0:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            markerCorners, markerIds, _ = detector.detectMarkers(gray)

            # increment disappearance counters
            for mid in list(marker_disappearance_counters.keys()):
                marker_disappearance_counters[mid] += 1

            if markerIds is not None:
                for i, marker_id in enumerate(markerIds.flatten()):
                    marker_disappearance_counters[marker_id] = 0
                    if marker_id in TARGET_IDS:
                        corners = markerCorners[i].reshape((4, 2))
                        cX = int(np.mean(corners[:, 0])); cY = int(np.mean(corners[:, 1]))
                        last_known_marker_info[marker_id] = {"position": (cX, cY), "corners": corners}

            for mid, count in list(marker_disappearance_counters.items()):
                if count > DISAPPEARANCE_THRESHOLD:
                    last_known_marker_info.pop(mid, None)
                    marker_disappearance_counters.pop(mid, None)

            # --- Robot control loop (single robot) ---
            robot = CART2
            state = robot["state"]
            current_time = time.time()

            robot_status_data = state.get("sensor_status", {"status": "unknown"})

            # Obstacle detection -> switch to AVOIDING if necessary
            if state["mode"] == "NAVIGATING" and robot_status_data.get("status") == "obstacle":
                triggered = robot_status_data.get("triggered_by", "front")
                print(f"⚠️ Obstacle detected by {robot['name']}! Sensors: {triggered}")
                if "right" in triggered:
                    state["avoid_direction"] = "left"
                elif "left" in triggered:
                    state["avoid_direction"] = "right"
                else:
                    state["avoid_direction"] = "left"
                state["mode"] = "AVOIDING"
                state["avoid_step"] = 1
                state["state_start_time"] = current_time

            command = "stop"; status_text = "Unknown"; status_color = (255,255,255); angle_deg = None

            if state["mode"] == "IDLE":
                command = "stop"
                status_text = f"{robot['name']}: Idle"
                status_color = (128, 128, 128)

            elif state["mode"] == "NAVIGATING":
                target_id = robot["destinations"][state["current_dest_index"]]
                command, status_text, status_color, angle_deg = calculate_robot_command(robot, ROBOTS, last_known_marker_info, target_id)
                if command == "stop" and ("Reached" in status_text):
                    state["mode"] = "WAITING_AT_DEST"
                    state["state_start_time"] = current_time

            elif state["mode"] == "WAITING_AT_DEST":
                command = "stop"
                elapsed_time = current_time - state["state_start_time"]
                current_dest_id = robot["destinations"][state["current_dest_index"]]
                dest_name = ID_NAMES.get(current_dest_id, f"ID {current_dest_id}")
                if elapsed_time > DESTINATION_WAIT_TIME:
                    print(f"✅ {robot['name']} finished waiting at {dest_name}. Advancing...")
                    state["current_dest_index"] += 1
                    if state["current_dest_index"] >= len(robot["destinations"]):
                        print(f"✅ {robot['name']} finished all destinations. Returning home.")
                        state["mode"] = "RETURNING_HOME"
                        status_text = f"{robot['name']}: Returning Home"
                        status_color = (0, 255, 255)
                    else:
                        state["mode"] = "NAVIGATING"
                        next_dest_id = robot["destinations"][state["current_dest_index"]]
                        next_dest_name = ID_NAMES.get(next_dest_id, f"ID {next_dest_id}")
                        status_text = f"{robot['name']}: Next: {next_dest_name}"
                        status_color = (0, 255, 255)
                else:
                    wait_remaining = DESTINATION_WAIT_TIME - elapsed_time
                    status_text = f"{robot['name']}: Waiting at {dest_name} ({wait_remaining:.1f}s)"
                    status_color = (0, 255, 0)

            elif state["mode"] == "RETURNING_HOME":
                target_id = robot["start_point_id"]
                command, status_text, status_color, angle_deg = calculate_robot_command(robot, ROBOTS, last_known_marker_info, target_id)
                if command == "stop" and ("Reached" in status_text):
                    print(f"🎉 {robot['name']} has returned to start. Task Complete.")
                    state["mode"] = "TASK_COMPLETE"
                    status_text = f"{robot['name']}: Task Complete"
                    status_color = (0, 255, 0)

            elif state["mode"] == "TASK_COMPLETE":
                command = "stop"
                status_text = f"{robot['name']}: Task Complete"
                status_color = (0, 255, 0)

            elif state["mode"] == "AVOIDING":
                elapsed_time = current_time - state["state_start_time"]
                if state["avoid_step"] == 1:
                    command, status_text, status_color = "reverse", f"{robot['name']}: Avoiding (Reverse)", (0, 165, 255)
                    if elapsed_time > AVOID_REVERSE_DURATION:
                        state["avoid_step"] = 2
                        state["state_start_time"] = current_time
                elif state["avoid_step"] == 2:
                    command = state["avoid_direction"]
                    status_text = f"{robot['name']}: Avoiding (Turn {command})"
                    status_color = (0, 165, 255)
                    if elapsed_time > AVOID_TURN_DURATION:
                        print(f"✅ {robot['name']} finished avoidance.")
                        state["mode"] = "NAVIGATING"
                        state["avoid_step"] = 0
                        command = "stop"

            if status_text == "Unknown":
                status_text = robot["state"].get("status_text", status_text)

            # send command to robot
            send_command(command, robot)
            robot["state"]["status_text"] = status_text
            robot["state"]["status_color"] = status_color

            angle_str = f"{int(angle_deg)}°" if angle_deg is not None else "N/A"
            target_id = -1
            if state["mode"] == "NAVIGATING":
                target_id = robot["destinations"][state["current_dest_index"]]
            elif state["mode"] == "RETURNING_HOME":
                target_id = robot["start_point_id"]

            print(f"DEBUG [{robot['name']}]: Mode={state['mode']}, Command={command}, Angle={angle_str}, Target=ID {target_id}")

            # Drawing
            if ENABLE_VISUALS:
                for marker_id, info in last_known_marker_info.items():
                    cv2.polylines(frame, [info["corners"].astype(np.int32)], True, (0, 255, 0), 2)
                    name = ID_NAMES.get(marker_id, f"ID: {marker_id}")
                    cv2.putText(frame, name, (int(info["corners"][0][0]), int(info["corners"][0][1]) - 15),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 100, 0), 2)
                    if marker_id in (CART2["destinations"] + [CART2["start_point_id"]]):
                        cv2.circle(frame, info["position"], ROBOT_SAFETY_RADIUS, (0, 255, 255), 2)

                # robot status text near the robot
                if robot["id"] in last_known_marker_info:
                    cart_pos = last_known_marker_info[robot["id"]]["position"]
                    cv2.putText(frame, robot["state"].get("status_text", ""), (cart_pos[0] - 100, cart_pos[1] - 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, robot["state"].get("status_color", (255,255,255)), 2)

                # top-right command summary
                y_text_pos = 40
                x_text_pos = PROCESSING_WIDTH - 300
                line_height = 30
                cv2.putText(frame, "ROBOT COMMANDS", (x_text_pos, y_text_pos - line_height // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
                display_text = f"{robot['name']}: {robot['state'].get('last_sent_command','N/A')} [{robot['state']['mode']}]"
                cv2.putText(frame, display_text, (x_text_pos, y_text_pos),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, robot["state"].get("status_color", (255,255,255)), 2)

                cv2.imshow("Cart 2 Controller", frame)

        # key handling
        if cv2.waitKey(1) & 0xFF == ord('q'):
            send_command("stop", CART2)
            print("🛑 Exiting..."); break

    vs.stop()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
