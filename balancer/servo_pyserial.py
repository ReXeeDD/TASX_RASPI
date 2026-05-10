import serial
import time
import customtkinter as ctk

# --- CONFIGURATION ---
PORT = '/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.2:1.0-port0'
BAUD = 1000000

class TASXControl(ctk.CTk):
    def __init__(self):
        super().__init__()
        self.title("TASX Quad-Servo Control & Tuning")
        self.geometry("1100x650")
        
        # Serial Setup
        try:
            self.ser = serial.Serial(PORT, BAUD, timeout=0.02, write_timeout=0.02)
            print(f"Connected to {PORT}")
        except Exception as e:
            print(f"Serial Error: {e}")
            self.ser = None

        self.servo_data = {
            1: {"type": "SCS", "label": "Hip Left", "min": 0, "max": 4095},
            2: {"type": "SCS", "label": "Hip Right", "min": 0, "max": 4095},
            3: {"type": "SMS", "label": "Knee Left", "min": 0, "max": 4095},
            4: {"type": "SMS", "label": "Knee Right", "min": 0, "max": 4095}
        }

        self.motor_widgets = {}
        self.setup_ui()
        
        # Initialize communication
        self.after(500, self.read_initial_pid)
        self.after(1000, self.start_status_read_loop)

    def setup_ui(self):
        self.grid_columnconfigure((0, 1), weight=1)
        self.grid_rowconfigure((1, 2), weight=1)
        
        ctk.CTkLabel(self, text="TASX ROBOT GAIT CONTROL", font=("Arial", 22, "bold")).grid(row=0, column=0, columnspan=2, pady=10)

        for i, (s_id, info) in enumerate(self.servo_data.items()):
            col = 0 if i < 2 else 1
            row = (i % 2) + 1
            
            frame = ctk.CTkFrame(self)
            frame.grid(row=row, column=col, padx=10, pady=10, sticky="nsew")
            
            ctk.CTkLabel(frame, text=f"{info['label']} (ID: {s_id} - {info['type']})", font=("Arial", 16, "bold")).pack(pady=5)
            
            content_frame = ctk.CTkFrame(frame, fg_color="transparent")
            content_frame.pack(fill="both", expand=True, padx=5, pady=5)
            
            ctrl_frame = ctk.CTkFrame(content_frame)
            ctrl_frame.pack(side="left", fill="both", expand=True, padx=5)
            
            stat_frame = ctk.CTkFrame(content_frame)
            stat_frame.pack(side="right", fill="both", expand=True, padx=5)
            
            # --- Controls Section ---
            ctk.CTkLabel(ctrl_frame, text="Controls", font=("Arial", 12, "bold")).pack(pady=(5,0))
            
            # Position
            pos_frame = ctk.CTkFrame(ctrl_frame, fg_color="transparent")
            pos_frame.pack(fill="x", padx=10)
            ctk.CTkLabel(pos_frame, text="Goal Pos:", anchor="w").pack(side="left")
            pos_entry = ctk.CTkEntry(pos_frame, width=60, height=24)
            pos_entry.insert(0, "2048")
            pos_entry.pack(side="left", padx=5)
            
            pos_slider = ctk.CTkSlider(ctrl_frame, from_=info['min'], to=info['max'], 
                                   command=lambda v, id=s_id, ent=pos_entry: self.move_servo(id, v, ent))
            pos_slider.set(2048)
            pos_slider.pack(fill="x", padx=10, pady=(5, 10))
            
            pos_entry.bind("<Return>", lambda e, id=s_id, ent=pos_entry, sld=pos_slider: self.on_pos_entry(id, ent, sld))
            pos_entry.bind("<FocusOut>", lambda e, id=s_id, ent=pos_entry, sld=pos_slider: self.on_pos_entry(id, ent, sld))
            
            # PID Sliders
            # P
            p_frame = ctk.CTkFrame(ctrl_frame, fg_color="transparent")
            p_frame.pack(fill="x", padx=10, pady=2)
            ctk.CTkLabel(p_frame, text="P:", width=20, anchor="w").pack(side="left")
            p_entry = ctk.CTkEntry(p_frame, width=40, height=24)
            p_entry.insert(0, "0")
            p_entry.pack(side="left")
            p_slider = ctk.CTkSlider(p_frame, from_=0, to=255, 
                                   command=lambda v, id=s_id, ent=p_entry: self.write_pid(id, 21, v, ent))
            p_slider.set(0)
            p_slider.pack(side="left", fill="x", expand=True, padx=(5, 0))
            p_entry.bind("<Return>", lambda e, id=s_id, ent=p_entry, sld=p_slider: self.on_pid_entry(id, 21, ent, sld))
            p_entry.bind("<FocusOut>", lambda e, id=s_id, ent=p_entry, sld=p_slider: self.on_pid_entry(id, 21, ent, sld))

            # I
            i_frame = ctk.CTkFrame(ctrl_frame, fg_color="transparent")
            i_frame.pack(fill="x", padx=10, pady=2)
            ctk.CTkLabel(i_frame, text="I:", width=20, anchor="w").pack(side="left")
            i_entry = ctk.CTkEntry(i_frame, width=40, height=24)
            i_entry.insert(0, "0")
            i_entry.pack(side="left")
            i_slider = ctk.CTkSlider(i_frame, from_=0, to=255, 
                                   command=lambda v, id=s_id, ent=i_entry: self.write_pid(id, 23, v, ent))
            i_slider.set(0)
            i_slider.pack(side="left", fill="x", expand=True, padx=(5, 0))
            i_entry.bind("<Return>", lambda e, id=s_id, ent=i_entry, sld=i_slider: self.on_pid_entry(id, 23, ent, sld))
            i_entry.bind("<FocusOut>", lambda e, id=s_id, ent=i_entry, sld=i_slider: self.on_pid_entry(id, 23, ent, sld))

            # D
            d_frame = ctk.CTkFrame(ctrl_frame, fg_color="transparent")
            d_frame.pack(fill="x", padx=10, pady=2)
            ctk.CTkLabel(d_frame, text="D:", width=20, anchor="w").pack(side="left")
            d_entry = ctk.CTkEntry(d_frame, width=40, height=24)
            d_entry.insert(0, "0")
            d_entry.pack(side="left")
            d_slider = ctk.CTkSlider(d_frame, from_=0, to=255, 
                                   command=lambda v, id=s_id, ent=d_entry: self.write_pid(id, 22, v, ent))
            d_slider.set(0)
            d_slider.pack(side="left", fill="x", expand=True, padx=(5, 0))
            d_entry.bind("<Return>", lambda e, id=s_id, ent=d_entry, sld=d_slider: self.on_pid_entry(id, 22, ent, sld))
            d_entry.bind("<FocusOut>", lambda e, id=s_id, ent=d_entry, sld=d_slider: self.on_pid_entry(id, 22, ent, sld))
            
            # --- Status Section ---
            ctk.CTkLabel(stat_frame, text="Telemetry", font=("Arial", 12, "bold")).pack(pady=(5,5))
            
            status_str = ctk.StringVar(value="Waiting for data...")
            status_label = ctk.CTkLabel(stat_frame, textvariable=status_str, justify="left", font=("Consolas", 14))
            status_label.pack(anchor="w", padx=10)
            
            self.motor_widgets[s_id] = {
                "pos_entry": pos_entry,
                "p_slider": p_slider, "p_entry": p_entry,
                "i_slider": i_slider, "i_entry": i_entry,
                "d_slider": d_slider, "d_entry": d_entry,
                "status_str": status_str
            }

    def on_pos_entry(self, s_id, entry_widget, slider_widget):
        try:
            val = int(entry_widget.get())
            info = self.servo_data[s_id]
            val = max(info['min'], min(info['max'], val))
            slider_widget.set(val)
            self.move_servo(s_id, val, entry_widget)
            
            if entry_widget.get() != str(val):
                entry_widget.delete(0, "end")
                entry_widget.insert(0, str(val))
        except ValueError:
            pass

    def on_pid_entry(self, s_id, address, entry_widget, slider_widget):
        try:
            val = int(entry_widget.get())
            val = max(0, min(255, val))
            slider_widget.set(val)
            self.write_pid(s_id, address, val, entry_widget)
            
            if entry_widget.get() != str(val):
                entry_widget.delete(0, "end")
                entry_widget.insert(0, str(val))
        except ValueError:
            pass

    def write_pid(self, s_id, address, value, entry_widget):
        val = int(value)
        if entry_widget.get() != str(val):
            entry_widget.delete(0, "end")
            entry_widget.insert(0, str(val))
        data = [
            s_id, 
            0x04, 
            0x03, 
            address,
            val & 0xFF
        ]
        checksum = ~(sum(data) & 0xFF) & 0xFF
        packet = bytearray([0xFF, 0xFF] + data + [checksum])
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(packet)
            except Exception as e:
                pass

    def move_servo(self, s_id, value, entry_widget):
        val = int(value)
        if entry_widget.get() != str(val):
            entry_widget.delete(0, "end")
            entry_widget.insert(0, str(val))
        
        # Command Length: 7 (ID, Len(7), Inst, Addr, P_L, P_H, S_L, S_H)
        data = [
            s_id, 
            0x07, 
            0x03, 
            0x2A, 
            val & 0xFF, 
            (val >> 8) & 0xFF, 
            0x00, 
            0x00
        ]

        checksum = ~(sum(data) & 0xFF) & 0xFF
        packet = bytearray([0xFF, 0xFF] + data + [checksum])
        
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(packet)
            except Exception as e:
                pass

    def read_initial_pid(self):
        if not self.ser or not self.ser.is_open: return
        for s_id in self.servo_data.keys():
            self.ser.reset_input_buffer()
            # Read 3 bytes starting from address 21 (P, D, I are 21, 22, 23)
            data = [s_id, 0x04, 0x02, 21, 3]
            checksum = ~(sum(data) & 0xFF) & 0xFF
            packet = bytearray([0xFF, 0xFF] + data + [checksum])
            try:
                self.ser.write(packet)
                resp = self.ser.read(9)
                if len(resp) == 9 and resp[0] == 0xFF and resp[1] == 0xFF and resp[2] == s_id:
                    csum = ~(sum(resp[2:8]) & 0xFF) & 0xFF
                    if csum == resp[8]:
                        p = resp[5]
                        d = resp[6]
                        i = resp[7]
                        
                        w = self.motor_widgets[s_id]
                        w["p_slider"].set(p)
                        if w["p_entry"].get() != str(p):
                            w["p_entry"].delete(0, "end")
                            w["p_entry"].insert(0, str(p))
                        w["d_slider"].set(d)
                        if w["d_entry"].get() != str(d):
                            w["d_entry"].delete(0, "end")
                            w["d_entry"].insert(0, str(d))
                        w["i_slider"].set(i)
                        if w["i_entry"].get() != str(i):
                            w["i_entry"].delete(0, "end")
                            w["i_entry"].insert(0, str(i))
            except Exception:
                pass
            time.sleep(0.01)

    def start_status_read_loop(self):
        self.servo_ids = list(self.servo_data.keys())
        self.current_read_idx = 0
        self.read_next_servo()

    def read_next_servo(self):
        if not self.ser or not self.ser.is_open: 
            return
            
        s_id = self.servo_ids[self.current_read_idx]
        
        try:
            self.ser.reset_input_buffer()
            # Read 22 bytes starting from address 42
            data = [s_id, 0x04, 0x02, 42, 22]
            checksum = ~(sum(data) & 0xFF) & 0xFF
            packet = bytearray([0xFF, 0xFF] + data + [checksum])
            
            self.ser.write(packet)
            resp = self.ser.read(28)
            
            if len(resp) == 28 and resp[0] == 0xFF and resp[1] == 0xFF and resp[2] == s_id:
                csum = ~(sum(resp[2:27]) & 0xFF) & 0xFF
                if csum == resp[27]:
                    db = resp[5:27]
                    goal_pos = db[0] | (db[1] << 8)
                    run_speed = db[4] | (db[5] << 8)
                    cur_pos = db[14] | (db[15] << 8)
                    cur_speed_raw = db[16] | (db[17] << 8)
                    cur_load_raw = db[18] | (db[19] << 8)
                    cur_temp = db[21]
                    
                    # Process load (bit 10 is direction)
                    cur_load = (cur_load_raw & 0x3FF)
                    if cur_load_raw & 0x400:
                        cur_load = -cur_load
                        
                    # Process speed (bit 15 is direction)
                    cur_speed = (cur_speed_raw & 0x7FFF)
                    if cur_speed_raw & 0x8000:
                        cur_speed = -cur_speed
                        
                    status_text = (
                        f"Goal Pos  : {goal_pos}\n"
                        f"Cur Pos   : {cur_pos}\n"
                        f"Run Speed : {run_speed}\n"
                        f"Cur Speed : {cur_speed}\n"
                        f"Cur Load  : {cur_load}\n"
                        f"Cur Temp  : {cur_temp} \u00b0C"
                    )
                    
                    self.motor_widgets[s_id]["status_str"].set(status_text)
        except Exception:
            pass
            
        self.current_read_idx = (self.current_read_idx + 1) % len(self.servo_ids)
        self.after(50, self.read_next_servo)

if __name__ == "__main__":
    app = TASXControl()
    app.mainloop()
