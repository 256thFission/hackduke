from flask import Flask, jsonify, request
from apscheduler.schedulers.background import BackgroundScheduler
import threading
import time
import random
import odrive
from odrive.enums import *
import rover

app = Flask(__name__)

# --- Global State Managers ---
rover_stop_event = threading.Event()
rover_thread = None
odrive_lock = threading.Lock()
latest_depth_cm = None
depth_lock = threading.Lock()

OBSTACLE_THRESHOLD_CM = 61  # ~2 feet


# --- Core Methods ---

def rover_move_method():
    """Brownian navigation: drive forward, dodge obstacles detected by lidar."""
    print("[ROVER] Movement started.")
    rover_stop_event.clear()
    rover.forward()

    while not rover_stop_event.is_set():
        with depth_lock:
            depth = latest_depth_cm

        if depth is not None and depth < OBSTACLE_THRESHOLD_CM:
            print(f"[ROVER] Obstacle at {depth:.1f}cm — turning.")
            rover.stop()
            turn = rover.turn_left if random.random() < 0.5 else rover.turn_right
            turn()
            time.sleep(0.8)
            rover.stop()
            rover.forward()
        else:
            time.sleep(0.1)

    rover.stop()
    print("[ROVER] Movement halted.")


def execute_odrive_routine():
    """Stops the rover, executes the ODrive SLAM spin sequence, restarts the rover."""
    if not odrive_lock.acquire(blocking=False):
        print("[ODRIVE] Routine already running. Skipping trigger.")
        return

    try:
        print("[SYSTEM] Initiating ODrive routine...")

        # 1. Gracefully stop the rover
        rover_stop_event.set()
        global rover_thread
        if rover_thread and rover_thread.is_alive():
            rover_thread.join(timeout=2.0)

        # 2. Execute Hardware Sequence
        print("[ODRIVE] Searching for ODrive via USB...")
        my_drive = odrive.find_any()
        print("[ODRIVE] Connected!")

        try:
            print("[ODRIVE] Engaging closed-loop control...")
            my_drive.axis0.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
            time.sleep(0.1)

            print("[ODRIVE] Stage 1: Spinning at 0.5 RPS...")
            my_drive.axis0.controller.input_vel = 0.5
            time.sleep(2.0)

            print("[ODRIVE] Stage 2: Accelerating to 2.0 RPS...")
            my_drive.axis0.controller.input_vel = 2.0
            time.sleep(2.0)

        finally:
            print("[ODRIVE] Halting motor...")
            my_drive.axis0.controller.input_vel = 0.0
            time.sleep(0.5)
            print("[ODRIVE] Disengaging to idle...")
            my_drive.axis0.requested_state = AXIS_STATE_IDLE

        print("[SYSTEM] ODrive routine complete.")

    except Exception as e:
        print(f"[ERROR] ODrive routine failed: {e}")

    finally:
        odrive_lock.release()
        start_rover()


def start_rover():
    """Spawns rover movement in a background daemon thread."""
    global rover_thread
    if rover_thread is None or not rover_thread.is_alive():
        rover_thread = threading.Thread(target=rover_move_method, daemon=True)
        rover_thread.start()


# --- Scheduler (every 30s) ---
scheduler = BackgroundScheduler()
scheduler.add_job(func=execute_odrive_routine, trigger="interval", seconds=30)
scheduler.start()


# --- API Endpoints ---

@app.route('/')
def index():
    return '''
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body { font-family: sans-serif; display: flex; flex-direction: column; align-items: center; justify-content: center; height: 100vh; margin: 0; background: #111; color: #fff; }
    h1 { margin-bottom: 40px; font-size: 1.4rem; }
    button { width: 80vw; max-width: 320px; padding: 20px; margin: 10px; font-size: 1.2rem; border: none; border-radius: 12px; cursor: pointer; }
    #btn-odrive { background: #e74c3c; color: white; }
    #btn-rover  { background: #2ecc71; color: white; }
    #status { margin-top: 30px; font-size: 0.9rem; color: #aaa; }
  </style>
</head>
<body>
  <h1>Rover Control</h1>
  <button id="btn-odrive" onclick="trigger('/trigger-odrive')">Trigger ODrive (SLAM)</button>
  <button id="btn-rover"  onclick="trigger('/start-rover')">Start Rover</button>
  <div id="status">Ready.</div>
  <script>
    async function trigger(url) {
      document.getElementById('status').textContent = 'Sending...';
      const res = await fetch(url, { method: 'POST' });
      const data = await res.json();
      document.getElementById('status').textContent = data.message;
    }
  </script>
</body>
</html>
'''


@app.route('/trigger-odrive', methods=['POST'])
def trigger_odrive_api():
    """Triggers the ODrive SLAM spin asynchronously."""
    threading.Thread(target=execute_odrive_routine, daemon=True).start()
    return jsonify({"status": "success", "message": "ODrive routine triggered."}), 200


@app.route('/start-rover', methods=['POST'])
def start_rover_api():
    """Manually resumes rover movement."""
    start_rover()
    return jsonify({"status": "success", "message": "Rover started."}), 200


@app.route('/depth', methods=['POST'])
def depth_api():
    """Receives lidar depth reading from coworker's service."""
    global latest_depth_cm
    data = request.get_json(silent=True) or {}
    dist = data.get('distance_cm')
    if dist is None:
        return jsonify({"status": "error", "message": "Missing distance_cm"}), 400
    with depth_lock:
        latest_depth_cm = float(dist)
    return jsonify({"status": "ok"}), 200


# --- Entry Point ---
if __name__ == '__main__':
    import atexit
    atexit.register(lambda: scheduler.shutdown())
    atexit.register(rover.cleanup)

    rover.setup()
    start_rover()

    # use_reloader=False prevents double-spawning the scheduler
    app.run(host='0.0.0.0', port=5000, use_reloader=False)
