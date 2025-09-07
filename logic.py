import socket
import json
import datetime
import cv2
from ultralytics import YOLO
import time
import torch
import requests
import threading

# ==========================
# UDP settings
# ==========================
UDP_IP = "0.0.0.0"
UDP_PORT = 8888

# ==========================
# Arduino WiFi settings
# ==========================
ARDUINO_IP = "192.168.137.13"  # Replace with your Arduino's IP address
ARDUINO_PORT = 8080

# ==========================
# YOLO + GPU settings
# ==========================
cam = 0  # "http://192.168.0.231:4747/video"  # Replace with camera or 0 for webcam
print(f"CUDA available: {torch.cuda.is_available()}")
if torch.cuda.is_available():
    print(f"GPU: {torch.cuda.get_device_name(0)}")
else:
    print("Running on CPU")

model = YOLO('yolov8n.pt')
if torch.cuda.is_available():
    model.to('cuda')
    print("Model loaded on GPU")

CONF_THRESHOLD = 0.3
CLASS_FILTER = [0]  # person class only
IMGSZ = 640        # input image size
USE_HALF = True    # use FP16 on GPU

# ==========================
# Timeouts (seconds)
# ==========================
NO_DETECTION_TIMEOUT = 5
NO_HUMAN_TIMEOUT = 10

# ==========================
# State for YOLO logs and sensor tracking
# ==========================
last_human_count = -1
frame_count = 0
start_time = time.time()
arduino_active = False

# Sensor state tracking
last_radar_detected = False
last_pir_detected = False
last_vibration_detected = False


def send_arduino_command(command):
    """Send HTTP command to Arduino"""
    try:
        url = f"http://{ARDUINO_IP}:{ARDUINO_PORT}/{command}"
        response = requests.get(url, timeout=2)
        print(f"[ARDUINO] Command '{command}' sent successfully: {response.status_code}")
        return True
    except Exception as e:
        print(f"[ARDUINO] Failed to send command '{command}': {e}")
        return False


def send_arduino_udp_command(command):
    """Alternative: Send UDP command to Arduino"""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        message = json.dumps({"command": command, "timestamp": datetime.datetime.now().isoformat()})
        sock.sendto(message.encode('utf-8'), (ARDUINO_IP, ARDUINO_PORT))
        sock.close()
        print(f"[ARDUINO] UDP Command '{command}' sent successfully")
        return True
    except Exception as e:
        print(f"[ARDUINO] Failed to send UDP command '{command}': {e}")
        return False


def start_arduino_flapping():
    """Start Arduino flapping motion"""
    global arduino_active
    if not arduino_active:
        if send_arduino_command("start"):
            arduino_active = True
            print("[ARDUINO] Flapping motion started")


def stop_arduino_flapping():
    """Stop Arduino flapping motion"""
    global arduino_active
    if arduino_active:
        if send_arduino_command("stop"):
            arduino_active = False
            print("[ARDUINO] Flapping motion stopped")


def analyze_and_track(frame):
    """Run YOLO tracking on a frame and draw bounding boxes."""
    global last_human_count, frame_count
    frame_count += 1

    results = model.track(
        frame,
        persist=True,
        conf=CONF_THRESHOLD,
        classes=CLASS_FILTER,
        tracker="bytetrack.yaml",
        device='cuda' if torch.cuda.is_available() else 'cpu',
        imgsz=IMGSZ,
        half=USE_HALF if torch.cuda.is_available() else False
    )

    human_count = 0

    if results[0].boxes is not None:
        for box in results[0].boxes:
            conf = box.conf[0].cpu().numpy()
            if conf < CONF_THRESHOLD:
                continue
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame, "Human", (x1, y1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
            human_count += 1

    # Log changes in human count and control Arduino
    if human_count != last_human_count:
        ts = datetime.datetime.now().strftime("%H:%M:%S")
        if human_count > 0:
            print(f"[{ts}] [YOLO] Human detected — Count: {human_count}")
            start_arduino_flapping()  # Start Arduino when human detected
        else:
            print(f"[{ts}] [YOLO] No human detected")
            stop_arduino_flapping()   # Stop Arduino when no human
        last_human_count = human_count

    return frame, human_count > 0, human_count


def display_fps_and_sensors(frame):
    """Display FPS, GPU memory usage, and sensor status on the frame."""
    global frame_count, start_time, last_radar_detected, last_pir_detected, last_vibration_detected

    elapsed_time = time.time() - start_time
    fps = frame_count / elapsed_time if elapsed_time > 0 else 0

    # FPS display
    cv2.putText(
        frame, f'FPS: {fps:.1f}', (10, 30),
        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2
    )

    # GPU memory display
    if torch.cuda.is_available():
        gpu_memory = torch.cuda.memory_allocated() / 1024**3
        cv2.putText(
            frame, f'GPU Mem: {gpu_memory:.1f}GB', (10, 60),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2
        )

    # Arduino status
    status_color = (0, 255, 0) if arduino_active else (0, 0, 255)
    status_text = "Arduino: ACTIVE" if arduino_active else "Arduino: INACTIVE"
    cv2.putText(
        frame, status_text, (10, 90),
        cv2.FONT_HERSHEY_SIMPLEX, 0.5, status_color, 2
    )

    # Sensor status display
    y_offset = 120
    
    # PIR status
    pir_color = (0, 255, 0) if last_pir_detected else (128, 128, 128)
    pir_text = "PIR: ACTIVE" if last_pir_detected else "PIR: IDLE"
    cv2.putText(frame, pir_text, (10, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.5, pir_color, 2)
    
    # Radar status
    radar_color = (0, 255, 0) if last_radar_detected else (128, 128, 128)
    radar_text = "RADAR: ACTIVE" if last_radar_detected else "RADAR: IDLE"
    cv2.putText(frame, radar_text, (10, y_offset + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, radar_color, 2)
    
    # Vibration status
    vibration_color = (255, 165, 0) if last_vibration_detected else (128, 128, 128)  # Orange when active
    vibration_text = "VIBRATION: ACTIVE" if last_vibration_detected else "VIBRATION: IDLE"
    cv2.putText(frame, vibration_text, (10, y_offset + 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, vibration_color, 2)

    # Combined detection indicator
    if last_pir_detected and last_radar_detected:
        cv2.putText(frame, "COMBINED: CONFIRMED", (10, y_offset + 75), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

    return frame


def run_yolo_camera(trigger_source, radar_status_fn):
    cap = cv2.VideoCapture(cam)

    # Warm-up frames
    print("Warming up camera (stabilizing auto-exposure/white balance)...")
    for _ in range(20):
        ret, _ = cap.read()
        if not ret:
            break
    time.sleep(0.5)
    print("Camera ready. Starting YOLO detection.")

    print(f"YOLO camera started. Trigger source={trigger_source}. "
          f"NO_DETECTION_TIMEOUT={NO_DETECTION_TIMEOUT}s, NO_HUMAN_TIMEOUT={NO_HUMAN_TIMEOUT}s. "
          "Press 'q' to exit.")

    start_time_local = time.time()
    last_seen_time = start_time_local
    ever_detected = False

    global frame_count, start_time
    frame_count = 0
    start_time = time.time()

    while True:
        ret, frame = cap.read()
        if not ret:
            print("Warning: failed to read frame from camera — retrying...")
            time.sleep(0.2)
            continue

        tracked_frame, human_detected, human_count = analyze_and_track(frame)
        tracked_frame = display_fps_and_sensors(tracked_frame)
        cv2.imshow("YOLOv8 Tracking with Sensors", tracked_frame)

        now = time.time()

        if human_detected:
            last_seen_time = now
            if not ever_detected:
                ever_detected = True
                print("First human detected — switching to post-detection timeout mode.")

        # Timeout handling
        if not ever_detected:
            elapsed_since_start = now - start_time_local
            effective_timeout = NO_DETECTION_TIMEOUT * 2 if trigger_source == "RADAR" else NO_DETECTION_TIMEOUT

            if trigger_source == "RADAR" and radar_status_fn():
                effective_timeout = float("inf")
                print("[INFO] Radar still detecting — keeping camera alive.")

            if elapsed_since_start >= effective_timeout:
                print(f"No humans detected at all for {effective_timeout}s (trigger={trigger_source}). Stopping camera.")
                stop_arduino_flapping()  # Stop Arduino when camera stops
                break
        else:
            elapsed_since_seen = now - last_seen_time
            if trigger_source == "RADAR" and radar_status_fn():
                elapsed_since_seen = 0
                print("[INFO] Radar still detecting — extending camera session.")

            if elapsed_since_seen >= NO_HUMAN_TIMEOUT:
                print(f"No humans detected for {NO_HUMAN_TIMEOUT}s after last seen. Stopping camera.")
                stop_arduino_flapping()  # Stop Arduino when camera stops
                break

        # Key controls
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            print("Manual exit requested.")
            stop_arduino_flapping()  # Stop Arduino on manual exit
            break
        elif key == ord('s'):
            filename = f"tracked_frame_{int(time.time())}.jpg"
            cv2.imwrite(filename, tracked_frame)
            print(f"Frame saved as {filename}")
        elif key == ord('r'):
            frame_count = 0
            start_time = time.time()
            print("FPS counter reset")
        elif key == ord('a'):
            # Manual Arduino control for testing
            if arduino_active:
                stop_arduino_flapping()
            else:
                start_arduino_flapping()

    cap.release()
    cv2.destroyAllWindows()


def print_sensor_status():
    """Print current sensor status summary"""
    global last_radar_detected, last_pir_detected, last_vibration_detected
    
    status_symbols = {
        True: "🟢 ACTIVE",
        False: "⚪ IDLE"
    }
    
    print(f"[SENSORS] PIR: {status_symbols[last_pir_detected]} | "
          f"RADAR: {status_symbols[last_radar_detected]} | "
          f"VIBRATION: {status_symbols[last_vibration_detected]}")


def main():
    global last_radar_detected, last_pir_detected, last_vibration_detected
    
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    print(f"Listening for ESP32 data on {UDP_IP}:{UDP_PORT}")
    print(f"Arduino configured at {ARDUINO_IP}:{ARDUINO_PORT}")
    print("Sensor Legend: 🟢 ACTIVE | ⚪ IDLE | 🟡 VIBRATION")

    while True:
        try:
            data, addr = sock.recvfrom(1024)
            json_data = json.loads(data.decode('utf-8'))

            timestamp = datetime.datetime.now().strftime('%H:%M:%S')
            sensor = json_data.get('sensor', 'UNKNOWN')
            status = json_data.get('status', 'UNKNOWN')
            message = json_data.get('message', '')

            # Update sensor states from JSON data
            if 'pir_active' in json_data:
                last_pir_detected = json_data['pir_active']
            if 'radar_active' in json_data:
                last_radar_detected = json_data['radar_active']
            if 'vibration_active' in json_data:
                last_vibration_detected = json_data['vibration_active']

            # Handle specific sensor events
            if sensor == "RADAR":
                if status == "DETECTED":
                    print(f"[{timestamp}] [RADAR] 🔴 DETECTED")
                elif status == "CLEAR":
                    print(f"[{timestamp}] [RADAR] ⚪ CLEAR")

            elif sensor == "PIR":
                if status == "DETECTED":
                    print(f"[{timestamp}] [PIR] 🟡 MOTION DETECTED")
                elif status == "RESET":
                    print(f"[{timestamp}] [PIR] ⚪ RESET")

            elif sensor == "MPU6050":
                if status == "VIBRATION":
                    print(f"[{timestamp}] [VIBRATION] ⚡ DETECTED - {message}")
                elif status == "STABLE":
                    print(f"[{timestamp}] [VIBRATION] ✅ STABLE")

            elif sensor == "COMBINED":
                if status == "CONFIRMED":
                    print(f"[{timestamp}] 🎯 COMBINED DETECTION CONFIRMED 🎯")
                    print_sensor_status()
                elif status == "LOST":
                    print(f"[{timestamp}] [COMBINED] Detection lost")

            # Periodic status reports (less verbose)
            elif sensor in ["RADAR", "PIR", "MPU6050"] and status in ["ACTIVE", "IDLE"]:
                # Only print periodic updates every 10 seconds to reduce noise
                if int(time.time()) % 10 == 0:
                    print_sensor_status()

            # Trigger camera based on detections
            if (sensor == "COMBINED" and status == "CONFIRMED") or \
               (sensor == "RADAR" and status == "DETECTED"):
                print(f"[{timestamp}] 🚨 HUMAN PRESENCE TRIGGERED BY {sensor} 🚨")
                print_sensor_status()
                run_yolo_camera(sensor, lambda: last_radar_detected)
                print("Waiting for next sensor trigger...")

        except KeyboardInterrupt:
            print("\nShutting down receiver...")
            stop_arduino_flapping()  # Stop Arduino on shutdown
            break
        except json.JSONDecodeError as e:
            print(f"JSON decode error: {e}")
        except Exception as e:
            print(f"Error: {e}")

    sock.close()


if __name__ == "__main__":
    main()