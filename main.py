"""
main.py — 3D Scanner Controller
================================
Integrates stepper motor, camera, and push button into a full scan sequence.

Flow:
    1. System initializes GPIO, motor, and camera once at startup.
    2. Camera stays alive between scans to avoid picamera2 re-init errors.
    3. Button press → stabilization delay → scan loop (motor step + capture ×200).
    4. Motor coils de-energized after each scan; camera stays running.

Usage:
    python3 main.py
"""

import os
import time
import logging
import datetime
import RPi.GPIO as GPIO
import subprocess
from camera import ScannerCamera

# ==============================================================================
# GPIO PIN DEFINITIONS (BCM numbering)
# ==============================================================================

# Stepper motor coil pins (L298N IN1–IN4)
MOTOR_PINS = [23, 25, 24, 12]

# Push button — pulled UP internally; pressing connects to GND
BUTTON_PIN = 17

# ==============================================================================
# SCAN CONFIGURATION
# ==============================================================================

TOTAL_FRAMES       = 200          # Number of images to capture per scan
STEPS_PER_FRAME    = 2  # Motor half-steps between each capture
                                  # (400 steps/rev ÷ 200 frames = 2 steps/frame)
MOTOR_STEP_DELAY   = 0.03         # Seconds between half-steps (controls speed)
SETTLE_DELAY       = 0.4         # Seconds to wait after last step before capture
CAMERA_WARMUP      = 3            # Seconds for camera AE/AWB to stabilise
IMAGE_RESOLUTION   = (3280, 2464) # Native Pi Cam V2 resolution
OUTPUT_ROOT        = "/home/pi/scans"  # Root directory for all scan sessions

# ==============================================================================
# CAMERA EXPOSURE SETTINGS
# ==============================================================================
# Set MANUAL_EXPOSURE = True to lock exposure (recommended for consistent scans).
# Set MANUAL_EXPOSURE = False to let the camera use Auto Exposure.
#
# EXPOSURE_TIME:   Shutter speed in microseconds.
#                  Examples: 5000 = 5ms, 10000 = 10ms, 20000 = 20ms
#                  Lower value → darker image, less motion blur.
#
# ANALOGUE_GAIN:   ISO-equivalent sensitivity (1.0 = lowest noise, up to ~8.0).
#                  Lower value → less noise, less brightness.

MANUAL_EXPOSURE = True
EXPOSURE_TIME   = 10000   # microseconds — adjust this to control brightness
ANALOGUE_GAIN   = 1.0    # 1.0–8.0 — keep low to reduce noise

# ==============================================================================
# MOTOR HALF-STEP SEQUENCE
# ==============================================================================

HALF_STEP = [
    [1, 0, 0, 1],
    [1, 0, 0, 0],
    [1, 1, 0, 0],
    [0, 1, 0, 0],
    [0, 1, 1, 0],
    [0, 0, 1, 0],
    [0, 0, 1, 1],
    [0, 0, 0, 1],
]

# ==============================================================================
# LOGGING
# ==============================================================================

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("scanner")

# ==============================================================================
# STEPPER MOTOR CLASS
# ==============================================================================

class StepperMotor:
    """
    Manages a 4-wire stepper motor driven via L298N using half-step sequences.
    Wraps the pin-level logic so main.py stays readable.
    """

    def __init__(self, pins: list[int], step_delay: float = MOTOR_STEP_DELAY):
        self.pins = pins
        self.step_delay = step_delay
        self._step_index = 0  # Tracks position in HALF_STEP table

    def setup(self):
        """Configure GPIO pins as outputs and set them LOW."""
        for pin in self.pins:
            GPIO.setup(pin, GPIO.OUT)
            GPIO.output(pin, GPIO.LOW)
        log.info("Motor GPIO pins configured: %s", self.pins)

    def _apply_step(self, state: list[int]):
        """Push a single half-step state to the coil pins."""
        for pin, val in zip(self.pins, state):
            GPIO.output(pin, val)

    def advance(self, steps: int = 1):
        """
        Advance the motor by `steps` half-steps in the forward direction.
        Blocks until all steps are complete.
        """
        for _ in range(steps):
            self._apply_step(HALF_STEP[self._step_index % 8])
            self._step_index += 1
            time.sleep(self.step_delay)

    def power_off(self):
        """De-energize all coils to prevent overheating when idle."""
        for pin in self.pins:
            GPIO.output(pin, GPIO.LOW)
        log.info("Motor coils de-energized.")

# ==============================================================================
# SCAN SESSION
# ==============================================================================

def create_output_directory() -> str:
    # Simply use the OUTPUT_ROOT without appending a timestamp
    os.makedirs(OUTPUT_ROOT, exist_ok=True)
    log.info("Output directory: %s", OUTPUT_ROOT)
    return OUTPUT_ROOT


def apply_exposure_settings(camera: ScannerCamera):
    """
    Apply exposure settings to the camera based on the configuration above.
    Call this once after camera.initialize().
    """
    if MANUAL_EXPOSURE:
        camera.picam2.set_controls({
            "AeEnable":     False,          # Disable Auto Exposure
            "ExposureTime": EXPOSURE_TIME,  # Lock shutter speed (microseconds)
            "AnalogueGain": ANALOGUE_GAIN,  # Lock gain (ISO equivalent)
        })
        log.info(
            "Manual exposure set — ExposureTime: %dµs, AnalogueGain: %.1f",
            EXPOSURE_TIME, ANALOGUE_GAIN,
        )
    else:
        camera.picam2.set_controls({"AeEnable": True})
        log.info("Auto Exposure enabled.")


def run_scan_session(motor: StepperMotor, camera: ScannerCamera):
    """
    Execute one complete 360° scan.
    The camera is passed in (already initialized) so picamera2 is never
    restarted between scans — avoids the '__init__ sequence did not complete' error.
    Motor coils are de-energized at the end regardless of success or failure.
    """
    import cv2

    session_dir = create_output_directory()
    frame_idx = 0

    try:
        # Brief stabilization delay so AE/AWB settle after the idle period
        log.info("Waiting %ds for camera stabilization...", CAMERA_WARMUP)
        time.sleep(CAMERA_WARMUP)

        log.info("Scan started — %d frames, %d steps/frame.", TOTAL_FRAMES, STEPS_PER_FRAME)
        scan_start = time.time()

        for frame_idx in range(TOTAL_FRAMES):
            frame_start = time.time()

            # 1. Advance motor by the configured number of half-steps
            motor.advance(steps=STEPS_PER_FRAME)

            # 2. Wait for vibrations to settle before capturing
            time.sleep(SETTLE_DELAY)

            # 3. Capture image directly via picamera2
            image = camera.picam2.capture_array()

            # Swap RGB to BGR so the laser saves as Red in OpenCV instead of Cyan
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)

            # 4. Save to session directory
            filename = os.path.join(session_dir, f"scan_frame_{frame_idx:03d}.jpg")
            cv2.imwrite(filename, image)

            elapsed_ms = (time.time() - frame_start) * 1000
            log.info("Frame %03d/%03d saved | %.0fms", frame_idx + 1, TOTAL_FRAMES, elapsed_ms)

        total_time = time.time() - scan_start
        log.info("Scan complete — %d frames in %.1fs → %s", TOTAL_FRAMES, total_time, session_dir)

        # ==========================================
        # NEW CODE: Trigger the 3D Processing Pipeline
        # ==========================================
        output_model_name = os.path.join(session_dir, "scanned_model")
        log.info("Starting 3D processing pipeline...")

        try:
            # We use subprocess to keep the heavy Open3D memory isolated from the camera loop
            subprocess.run(
                ["python3", "scan_processor.py", session_dir, output_model_name],
                check=True
            )
            log.info("3D processing complete! Check %s for your .obj and .xyz files.", session_dir)
        except subprocess.CalledProcessError as e:
            log.error("3D processing script failed with exit code %d", e.returncode)

    except Exception as exc:
        log.error("Scan failed at frame %d: %s", frame_idx, exc)
        raise

    finally:
        # De-energize coils so motor doesn't overheat while waiting for next scan
        motor.power_off()

# ==============================================================================
# BUTTON HANDLING
# ==============================================================================

def wait_for_button_press():
    """
    Block until the push button is pressed (active-LOW with internal pull-up).
    Includes a short debounce delay to ignore contact bounce.
    """
    log.info("Waiting for button press on GPIO %d...", BUTTON_PIN)

    # Poll until pin goes LOW (button pressed)
    while GPIO.input(BUTTON_PIN) == GPIO.HIGH:
        time.sleep(0.05)  # 50 ms poll interval — negligible CPU usage

    # Debounce: confirm button is still held after 50 ms
    time.sleep(0.05)
    if GPIO.input(BUTTON_PIN) == GPIO.LOW:
        log.info("Button press confirmed.")

    # Wait for release to prevent double-triggering
    while GPIO.input(BUTTON_PIN) == GPIO.LOW:
        time.sleep(0.05)

# ==============================================================================
# GPIO INITIALISATION & CLEANUP
# ==============================================================================

def setup_gpio():
    """Configure GPIO mode and all required pins."""
    GPIO.setmode(GPIO.BCM)
    GPIO.setwarnings(False)

    # Button pin: input with internal pull-up (press connects to GND)
    GPIO.setup(BUTTON_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)
    log.info("GPIO initialised. Button on pin %d (BCM).", BUTTON_PIN)


def cleanup_gpio():
    """Release all GPIO resources cleanly."""
    GPIO.cleanup()
    log.info("GPIO cleaned up.")

# ==============================================================================
# MAIN ENTRY POINT
# ==============================================================================

def main():
    """
    Main control loop:
      - Set up GPIO, motor, and camera ONCE at startup
      - Camera stays alive for the entire run (fixes picamera2 re-init error)
      - Loop: wait for button → scan → repeat
    """
    log.info("=== 3D Scanner starting ===")
    os.makedirs(OUTPUT_ROOT, exist_ok=True)

    setup_gpio()
    motor = StepperMotor(pins=MOTOR_PINS, step_delay=MOTOR_STEP_DELAY)
    motor.setup()

    # Initialize camera once — never stop/restart it between scans
    camera = ScannerCamera(total_frames=TOTAL_FRAMES, resolution=IMAGE_RESOLUTION)
    camera.initialize()
    log.info("Camera initialized and running.")

    # Apply exposure settings (manual or auto, based on config above)
    apply_exposure_settings(camera)

    log.info("System ready. Press the scan button to begin.")

    try:
        while True:
            # Block here until the operator presses the button
            wait_for_button_press()

            log.info("--- Starting new scan session ---")
            try:
                run_scan_session(motor, camera)
                log.info("Session done. Press button to scan again.")
            except Exception as exc:
                # Log but recover — system stays alive for the next scan
                log.error("Session ended with error: %s", exc)
                log.info("System recovered. Press button to scan again.")

    except KeyboardInterrupt:
        log.info("Interrupted by user (Ctrl+C).")

    finally:
        # Stop camera and clean up GPIO on exit
        camera.stop()
        cleanup_gpio()
        log.info("=== 3D Scanner shut down cleanly ===")


if __name__ == "__main__":
    main()