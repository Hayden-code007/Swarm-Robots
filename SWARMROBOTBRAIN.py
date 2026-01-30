import cv2
import numpy as np
import time
import requests
import math
import threading
from queue import Queue, Empty

# --- CONFIGURATION ---
CAMERA_URL = "http://10.200.223.248:4747/video"# YOUR PHONE CAMERA URL
FRAME_SKIP = 7
ANGLE_THRESHOLD_DEG = 45.0
ROBOT_SAFETY_RADIUS = 60 
DESTINATION_BOX_PADDING = 50
AVOID_REVERSE_DURATION = 1.5
AVOID_TURN_DURATION = 1.5
DESTINATION_WAIT_TIME = 3.0 # How long to wait at each stop (in seconds)
ENABLE_VISUALS = True
PROCESSING_WIDTH = 800  # Resize frame to this width for faster processing
PROCESSING_HEIGHT = 600 # Resize frame to this height

# --- ROBOT DEFINITIONS ---
ROBOTS = [
    {
        "id": 43, "name": "Cart 1", "ip": "10.200.223.160", 
        "destinations": [44, 45], # Go to 44, then 45
        "start_point_id": 46,     # Go to 46 when done
        "depends_on": None,       # Starts immediately
        "state": {
            "last_sent_command": None, "status_text": "Initializing...", "status_color": (255, 255, 255),
            "mode": "NAVIGATING", # Can be NAVIGATING, AVOIDING, WAITING_AT_DEST, RETURNING_HOME, TASK_COMPLETE
            "avoid_step": 0,
            "state_start_time": 0,
            "avoid_direction": "left",
            "current_dest_index": 0,
            "sensor_status": {"status": "unknown"}
        }
    },
    {
        "id": 42, "name": "Cart 2", "ip": "10.200.223.110", # <-- IMPORTANT: CHANGE THIS IP
        "destinations": [44, 45], # Go to 44, then 45
        "start_point_id": 40,     # Go to 40 when done
        "depends_on": 42,         # Waits for robot 42 (Cart 1)
        "state": {
            "last_sent_command": None, "status_text": "Waiting...", "status_color": (128, 128, 128),
            "mode": "IDLE", # Starts in IDLE mode
            "avoid_step": 0,
            "state_start_time": 0,
            "avoid_direction": "left",
            "current_dest_index": 0,
            "sensor_status": {"status": "unknown"}
        }
    }
]

# --- Auto-generate ID sets ---
TARGET_IDS = set()
DESTINATION_IDS_ONLY = set() 
ID_NAMES = {}
ROBOT_IDS_ONLY = set() 
for robot in ROBOTS:
    TARGET_IDS.add(robot["id"])
    ID_NAMES[robot["id"]] = robot["name"]
    ROBOT_IDS_ONLY.add(robot["id"])
    
    if robot["start_point_id"]:
        TARGET_IDS.add(robot["start_point_id"])
        DESTINATION_IDS_ONLY.add(robot["start_point_id"])
        
    for dest_id in robot["destinations"]:
        TARGET_IDS.add(dest_id)
        DESTINATION_IDS_ONLY.add(dest_id) 

# Manually add destination names
ID_NAMES[44] = "Destination"
ID_NAMES[45] = "Drop Off Point"
ID_NAMES[46] = "Cart 1 Start"
ID_NAMES[40] = "Cart 2 Start"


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
            if not self.stream.isOpened(): self.stopped = True; return
            (self.grabbed, self.frame) = self.stream.read()
            if not self.grabbed: self.stop(); return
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
    if command == "stop" or command != robot_config["state"]["last_sent_command"]:
        def _send():
            try:
                requests.get(f"http://{robot_config['ip']}/move?dir={command}&t={time.time()}", timeout=0.2)
            except requests.RequestException:
                pass
        threading.Thread(target=_send, daemon=True).start()
        print(f"Sent command '{command}' to {robot_config['name']} ({robot_config['ip']})")
        robot_config["state"]["last_sent_command"] = command

def poll_robot_statuses(robots_list):
    """
    Runs in a separate thread to continuously poll robot sensors
    without blocking the main loop.
    """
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
    Calculates the command needed to move a robot towards a specific target_id.
    """
    robot_id = robot["id"]
    dest_id = target_id
    
    command, status_text, status_color = "stop", f"{robot['name']}: Searching...", (0, 0, 255)
    angle_deg = None
    
    if robot_id not in marker_info: return command, status_text, status_color, angle_deg
    
    cart_pos = marker_info[robot_id]["position"]
    for other_robot in all_robots:
        if robot_id == other_robot["id"]: continue
        if other_robot["id"] in marker_info:
            dist = math.hypot(cart_pos[0] - marker_info[other_robot["id"]]["position"][0], cart_pos[1] - marker_info[other_robot["id"]]["position"][1])
            if dist < ROBOT_SAFETY_RADIUS: return "stop", f"{robot['name']}: Avoiding Collision!", (0, 165, 255), None
    
    dest_name = ID_NAMES.get(dest_id, f"ID {dest_id}")
    if dest_id not in marker_info: 
        return "stop", f"{robot['name']}: Searching for {dest_name}", (0, 255, 255), None 
    
    dest_pos = marker_info[dest_id]["position"]
    dest_corners = marker_info[dest_id]["corners"]
    
    x_min = min(c[0] for c in dest_corners) - DESTINATION_BOX_PADDING
    x_max = max(c[0] for c in dest_corners) + DESTINATION_BOX_PADDING
    y_min = min(c[1] for c in dest_corners) - DESTINATION_BOX_PADDING
    y_max = max(c[1] for c in dest_corners) + DESTINATION_BOX_PADDING
    
    if x_min < cart_pos[0] < x_max and y_min < cart_pos[1] < y_max: 
        return "stop", f"{robot['name']}: Reached {dest_name}", (0, 255, 0), None

    corners = marker_info[robot_id]["corners"]
    front_mid_x = (corners[0][0] + corners[1][0]) / 2
    front_mid_y = (corners[0][1] + corners[1][1]) / 2
    
    fwd_vec = (front_mid_x - cart_pos[0], front_mid_y - cart_pos[1])
    
    tgt_vec = (dest_pos[0] - cart_pos[0], dest_pos[1] - cart_pos[1])
    
    norm_fwd, norm_tgt = np.linalg.norm(fwd_vec), np.linalg.norm(tgt_vec)
    if norm_fwd > 0 and norm_tgt > 0:
        unit_fwd, unit_tgt = fwd_vec / norm_fwd, tgt_vec / norm_tgt
        dot_product = np.clip(np.dot(unit_fwd, unit_tgt), -1.0, 1.0)
        angle_deg = math.degrees(math.acos(dot_product))
        cross_z = unit_fwd[0] * unit_tgt[1] - unit_fwd[1] * unit_tgt[0]
        
        if angle_deg < ANGLE_THRESHOLD_DEG:
            command, status_text, status_color = "forward", f"{robot['name']}: To {dest_name}", (255, 100, 100)
        else:
            turn_dir = "left" if cross_z > 0 else "right"
            command, status_text, status_color = turn_dir, f"{robot['name']}: Turning to {dest_name}", (255, 0, 255)
            
    return command, status_text, status_color, angle_deg

if __name__ == "__main__":
    vs = VideoStream(CAMERA_URL).start()
    time.sleep(2.0)
    try:
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
        aruco_params = cv2.aruco.DetectorParameters()
        detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
    except AttributeError: print("❌ CRITICAL: Install 'opencv-contrib-python'"); exit()
    
    print("Starting background sensor polling...")
    status_thread = threading.Thread(target=poll_robot_statuses, args=(ROBOTS,), daemon=True)
    status_thread.start()
    
    print(f"🚀 Controlling {len(ROBOTS)} robots. Press 'q' to quit.")
    
    frame_count, last_known_marker_info, marker_disappearance_counters = 0, {}, {}
    DISAPPEARANCE_THRESHOLD = 5
    
    while True:
        frame = vs.read()
        if frame is None: continue
        
        frame = cv2.resize(frame, (PROCESSING_WIDTH, PROCESSING_HEIGHT)) 
        
        frame_count += 1
        
        if frame_count % FRAME_SKIP == 0:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            markerCorners, markerIds, _ = detector.detectMarkers(gray)
            
            for mid in list(marker_disappearance_counters.keys()): 
                marker_disappearance_counters[mid] += 1
                
            if markerIds is not None:
                for i, marker_id in enumerate(markerIds.flatten()):
                    marker_disappearance_counters[marker_id] = 0 
                    if marker_id in TARGET_IDS:
                        corners = markerCorners[i].reshape((4, 2)); 
                        cX, cY = int(np.mean(corners[:, 0])), int(np.mean(corners[:, 1])); 
                        last_known_marker_info[marker_id] = {"position": (cX, cY), "corners": corners}
            
            for mid, count in list(marker_disappearance_counters.items()):
                if count > DISAPPEARANCE_THRESHOLD: 
                    last_known_marker_info.pop(mid, None)
                    marker_disappearance_counters.pop(mid, None)
            
            # --- Main Robot Control Loop ---
            for robot in ROBOTS:
                command, status_text, status_color, angle_deg = "stop", "Unknown", (255, 255, 255), None
                current_time = time.time(); 
                state = robot["state"]
                
                robot_status_data = state.get("sensor_status", {"status": "unknown"})

                if state["mode"] not in ["IDLE", "TASK_COMPLETE"] and state["mode"] == "NAVIGATING" and robot_status_data["status"] == "obstacle":
                    triggered = robot_status_data.get("triggered_by", "front")
                    print(f"Obstacle detected by {robot['name']}! Sensors: {triggered}")
                    if "right" in triggered: state["avoid_direction"] = "left"
                    elif "left" in triggered: state["avoid_direction"] = "right"
                    else: state["avoid_direction"] = "left" 
                    state["mode"] = "AVOIDING"
                    state["avoid_step"] = 1
                    state["state_start_time"] = current_time

                
                if state["mode"] == "IDLE":
                    command = "stop"
                    dependency_id = robot.get("depends_on")
                    
                    if dependency_id is not None:
                        dependency_robot = None
                        for r in ROBOTS:
                            if r["id"] == dependency_id:
                                dependency_robot = r
                                break
                        
                        if dependency_robot and "Task Complete" in dependency_robot["state"]["status_text"]:
                            print(f"{robot['name']} starting tasks (dependency {dependency_robot['name']} finished).")
                            state["mode"] = "NAVIGATING"
                            status_text = "Starting task..."
                            status_color = (0, 255, 255)
                        else:
                            status_text = f"{robot['name']}: Waiting..."
                            status_color = (128, 128, 128) # Gray
                    else:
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
                        print(f" {robot['name']} finished waiting. Advancing...")
                        state["current_dest_index"] += 1
                        
                        if state["current_dest_index"] >= len(robot["destinations"]):
                            print(f" {robot['name']} finished all destinations. Returning home.")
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
                        print(f" {robot['name']} has returned to start. Task Complete.")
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
                            print(f" {robot['name']} finished avoidance.")
                            state["mode"] = "NAVIGATING"
                            state["avoid_step"] = 0
                            command = "stop"
                
                if status_text == "Unknown":
                    status_text = robot["state"]["status_text"]
                
                send_command(command, robot)
                robot["state"]["status_text"] = status_text; robot["state"]["status_color"] = status_color
                angle_str = f"{int(angle_deg)}°" if angle_deg is not None else "N/A"
                
                target_id = -1
                if state["mode"] == "NAVIGATING":
                    target_id = robot["destinations"][state["current_dest_index"]]
                elif state["mode"] == "RETURNING_HOME":
                    target_id = robot["start_point_id"]
                    
                print(f"DEBUG [{robot['name']}]: Mode={state['mode']}, Command={command}, Angle={angle_str}, Target=ID {target_id}")

            # --- Drawing (only on processed frames) ---
            if ENABLE_VISUALS:
                for marker_id, info in last_known_marker_info.items():
                    cv2.polylines(frame, [info["corners"].astype(np.int32)], True, (0, 255, 0), 2)
                    name = ID_NAMES.get(marker_id, f"ID: {marker_id}")
                    cv2.putText(frame, name, (int(info["corners"][0][0]), int(info["corners"][0][1]) - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 100, 0), 2)
                    
                    if marker_id in DESTINATION_IDS_ONLY:
                        cv2.circle(frame, info["position"], ROBOT_SAFETY_RADIUS, (0, 255, 255), 2) # Yellow circle
                    
                for robot in ROBOTS:
                    if robot["id"] in last_known_marker_info:
                        cart_pos = last_known_marker_info[robot["id"]]["position"] 
                        status_text, status_color = robot["state"].get("status_text", ""), robot["state"].get("status_color", (255, 255, 255))
                        cv2.putText(frame, status_text, (cart_pos[0] - 100, cart_pos[1] - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, status_color, 2)
                
                # <--- NEW: Display commands in top-right corner ---
                y_text_pos = 40
                x_text_pos = PROCESSING_WIDTH - 300 # X-coordinate for the command text
                line_height = 30
                
                cv2.putText(frame, "ROBOT COMMANDS", (x_text_pos, y_text_pos - line_height // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
                
                for robot in ROBOTS:
                    name = robot["name"]
                    command = robot["state"].get("last_sent_command", "N/A")
                    mode = robot["state"]["mode"]
                    color = robot["state"].get("status_color", (255, 255, 255))
                    
                    display_text = f"{name}: {command} [{mode}]"
                    
                    cv2.putText(frame, display_text, (x_text_pos, y_text_pos), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                    y_text_pos += line_height
                # <--- END NEW BLOCK ---

                cv2.imshow("Multi-Robot Controller", frame)

        # --- Key press (must run every loop) ---
        if cv2.waitKey(1) & 0xFF == ord('q'):
            for robot in ROBOTS: send_command("stop", robot)
            print(" Exiting..."); break
            
    vs.stop()
    cv2.destroyAllWindows()