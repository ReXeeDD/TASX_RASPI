import tkinter as tk
import serial
import time

# --- CONFIGURATION ---
# Using your existing ESP32 port from the TASX project
ESP_PORT = "/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.3:1.0-port0"
BAUD_RATE = 115200

class WheelSliderApp:
    def __init__(self, root):
        self.root = root
        self.root.title("TASX Wheel Manual Control")
        
        # Initialize Serial
        try:
            self.ser = serial.Serial(ESP_PORT, BAUD_RATE, timeout=0.1)
            print(f"? Connected to ESP32 on {ESP_PORT}")
        except Exception as e:
            print(f"? Connection Failed: {e}")
            self.ser = None

        # --- UI LAYOUT ---
        tk.Label(root, text="Left Wheel RPM", font=('Arial', 12)).pack(pady=5)
        self.left_slider = tk.Scale(root, from_=-200, to=200, orient=tk.HORIZONTAL, 
                                    length=400, command=self.update_wheels)
        self.left_slider.pack(padx=20, pady=5)

        tk.Label(root, text="Right Wheel RPM", font=('Arial', 12)).pack(pady=5)
        self.right_slider = tk.Scale(root, from_=-200, to=200, orient=tk.HORIZONTAL, 
                                     length=400, command=self.update_wheels)
        self.right_slider.pack(padx=20, pady=5)

        # Stop Button
        tk.Button(root, text="STOP ALL", bg="red", fg="white", font=('Arial', 14, 'bold'),
                  command=self.stop_all).pack(pady=20)

    def update_wheels(self, _=None):
        if self.ser:
            left_rpm = self.left_slider.get()
            right_rpm = self.right_slider.get()
            
            # Format: "left_rpm,right_rpm\n"
            # Note: Your main code uses -rpm for the second wheel, 
            # so we keep that logic here.
            cmd = f"{left_rpm:.1f},{-right_rpm:.1f}\n"
            self.ser.write(cmd.encode())

    def stop_all(self):
        self.left_slider.set(0)
        self.right_slider.set(0)
        self.update_wheels()

    def on_closing(self):
        self.stop_all()
        if self.ser:
            self.ser.close()
        self.root.destroy()

if __name__ == "__main__":
    root = tk.Tk()
    app = WheelSliderApp(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    root.mainloop()