#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import serial
import time
import sys

# --- CONFIGURATION ---
PORT = '/dev/serial/by-path/platform-fd500000.pcie-pci-0000:01:00.0-usb-0:1.2:1.0-port0'
BAUD = 1000000

class TASXHeadlessControl:
    def __init__(self):
        self.servo_data = {
            1: {"type": "SCS", "label": "Hip Left", "min": 0, "max": 4095},
            2: {"type": "SCS", "label": "Hip Right", "min": 0, "max": 4095},
            3: {"type": "SMS", "label": "Knee Left", "min": 0, "max": 4095},
            4: {"type": "SMS", "label": "Knee Right", "min": 0, "max": 4095}
        }
        self.servo_ids = list(self.servo_data.keys())

        # Serial Setup
        try:
            self.ser = serial.Serial(PORT, BAUD, timeout=0.05, write_timeout=0.05)
            print(f"✅ Connected to {PORT}")
        except Exception as e:
            print(f"❌ Serial Error: {e}")
            self.ser = None

    def write_pid(self, s_id, address, value):
        val = int(value)
        val = max(0, min(255, val))
        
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
                print(f"Write Error on ID {s_id}: {e}")

    def move_servo(self, s_id, value):
        info = self.servo_data.get(s_id)
        if not info:
            print(f"Invalid Servo ID: {s_id}")
            return

        val = int(value)
        val = max(info['min'], min(info['max'], val))
        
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
                print(f"Sent Pos {val} to ID {s_id}")
            except Exception as e:
                print(f"Write Error on ID {s_id}: {e}")

    def read_pid(self, s_id):
        if not self.ser or not self.ser.is_open: return None
        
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
                    return {"P": p, "I": i, "D": d}
        except Exception:
            pass
        return None

    def read_telemetry(self, s_id):
        if not self.ser or not self.ser.is_open: return None
            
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
                        
                    return {
                        "goal": goal_pos, "pos": cur_pos,
                        "rspeed": run_speed, "cspeed": cur_speed,
                        "load": cur_load, "temp": cur_temp
                    }
        except Exception:
            pass
        return None

    def print_all_status(self):
        print("\n=== TASX SERVO TELEMETRY ===")
        for s_id in self.servo_ids:
            label = self.servo_data[s_id]["label"]
            tel = self.read_telemetry(s_id)
            pid = self.read_pid(s_id)
            
            if tel and pid:
                print(f"ID {s_id} ({label}):")
                print(f"  Pos: {tel['pos']} / {tel['goal']} | Speed: {tel['cspeed']} | Load: {tel['load']} | Temp: {tel['temp']} °C")
                print(f"  PID: P={pid['P']}, I={pid['I']}, D={pid['D']}")
            else:
                print(f"ID {s_id} ({label}): No Response / Timeout")
            time.sleep(0.02)
        print("============================\n")

    def run_cli(self):
        print("""
TASX HEADLESS CONTROL READY
-----------------------------------------
Commands:
  status                   - Read all telemetry and PIDs
  pos <id> <val>           - Move servo (e.g., pos 1 2048)
  pos all <val>            - Move all servos at once
  pid <id> <P> <I> <D>     - Set PID for a servo (e.g., pid 1 32 0 16)
  q / quit                 - Exit
-----------------------------------------
        """)
        
        while True:
            try:
                cmd_input = input("TASX> ").strip().lower().split()
                if not cmd_input:
                    continue
                
                cmd = cmd_input[0]
                args = cmd_input[1:]
                
                if cmd in ['q', 'quit', 'exit']:
                    print("Exiting...")
                    break
                    
                elif cmd == 'status':
                    self.print_all_status()
                    
                elif cmd == 'pos':
                    if len(args) == 2:
                        target = args[0]
                        val = int(args[1])
                        if target == 'all':
                            for i in self.servo_ids:
                                self.move_servo(i, val)
                        else:
                            self.move_servo(int(target), val)
                    else:
                        print("Usage: pos <id> <val> OR pos all <val>")
                        
                elif cmd == 'pid':
                    if len(args) == 4:
                        s_id = int(args[0])
                        p = int(args[1])
                        i = int(args[2])
                        d = int(args[3])
                        # Addresses based on original: P=21, D=22, I=23
                        self.write_pid(s_id, 21, p)
                        time.sleep(0.01)
                        self.write_pid(s_id, 23, i)
                        time.sleep(0.01)
                        self.write_pid(s_id, 22, d)
                        print(f"Sent PID({p},{i},{d}) to ID {s_id}")
                    else:
                        print("Usage: pid <id> <P> <I> <D>")
                else:
                    print("Unknown command. Type 'status', 'pos', 'pid', or 'q'.")
                    
            except ValueError:
                print("Error: Please provide valid integers for ID and values.")
            except KeyboardInterrupt:
                print("\nExiting...")
                break
            except Exception as e:
                print(f"Error: {e}")

if __name__ == "__main__":
    app = TASXHeadlessControl()
    if app.ser:
        app.run_cli()
    else:
        print("Hardware disconnected. Exiting.")