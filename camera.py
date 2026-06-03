import time
import cv2
from picamera2 import Picamera2

class ScannerCamera:
    def __init__(self, total_frames=200, resolution=(1920, 1080)):
        """
        אתחול המחלקה עם הגדרות ברירת מחדל לסריקה.
        """
        self.total_frames = total_frames
        self.resolution = resolution
        self.picam2 = None

    def initialize(self):
        """
        הדלקה והגדרת המצלמה.
        """
        print("Initializing camera...")
        self.picam2 = Picamera2()
        config = self.picam2.create_preview_configuration(main={"size": self.resolution})
        self.picam2.configure(config)
        self.picam2.start()
        
        # נותנים למצלמה שתי שניות להתייצב (פוקוס וחשיפה לאור)
        print("Waiting 2 seconds for camera stabilization...")
        time.sleep(2)

    def run_scan(self, motor_delay=0.01, settle_delay=0.15):
        """
        ביצוע לולאת הסריקה והצילום.
        ניתן לשנות את זמני ההשהיה כשקוראים לפונקציה.
        """
        print(f"Starting camera scan for {self.total_frames} frames...")
        start_time_total = time.time()

        for frame in range(self.total_frames):
            start_step = time.time()
            
            # הדמיית זמן תנועת המנוע
            time.sleep(motor_delay)
            
            # זמן התייצבות מכנית למניעת מריחה
            time.sleep(settle_delay)
            
            # צילום התמונה
            image = self.picam2.capture_array()
            
            # שמירת התמונה לכרטיס הזיכרון
            filename = f"scan_frame_{frame:03d}.jpg"
            cv2.imwrite(filename, image)
            
            # חישוב הזמן שלקח הצעד הנוכחי
            end_step = time.time()
            step_time = (end_step - start_step) * 1000 # המרה למילי-שניות
            print(f"Captured {filename} | Step time: {step_time:.1f}ms")

        total_time = time.time() - start_time_total
        print("-" * 30)
        print("Camera scan complete!")
        print(f"Total time for {self.total_frames} frames: {total_time:.1f} seconds")

    def stop(self):
        """
        כיבוי בטוח של המצלמה.
        """
        if self.picam2 is not None:
            print("Stopping camera...")
            self.picam2.stop()
            self.picam2 = None

# ==========================================
# דוגמה לאיך להשתמש במחלקה שיצרנו:
# ==========================================
if __name__ == "__main__":
    # יצירת אובייקט של המצלמה (אפשר לשנות כאן את מספר הפריימים)
    scanner = ScannerCamera(total_frames=200)
    
    try:
        scanner.initialize()        # מדליקים את המצלמה
        scanner.run_scan()          # מריצים את הצילום
        
    finally:
        # בלוק finally מבטיח שגם אם התוכנית קורסת באמצע או שאתה עושה Ctrl+C,
        # המצלמה תכבה בצורה מסודרת ולא תיתקע ברקע.
        scanner.stop()