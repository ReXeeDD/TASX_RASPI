import serial
import time

class FeetechDriver:
    def __init__(self, port, baud=1000000):
        self.port = port
        self.baud = baud
        self.ser = None
        try:
            self.ser = serial.Serial(port, baud, timeout=0.02, write_timeout=0.02)
            print(f"✅ Feetech Driver connected on {port}")
        except Exception as e:
            print(f"❌ Serial Error: {e}")

    def _send_packet(self, data, expect_response=False):
        """Builds and sends the raw byte packet with checksum.
        
        On Feetech half-duplex bus, every WRITE instruction generates a
        status response from the servo. If we don't clear those responses,
        the serial buffer fills with garbage and corrupts future reads.
        """
        if self.ser and self.ser.is_open:
            checksum = ~(sum(data) & 0xFF) & 0xFF
            packet = bytearray([0xFF, 0xFF] + data + [checksum])
            try:
                self.ser.reset_input_buffer()   # clear any stale responses
                self.ser.write(packet)
                self.ser.flush()                # ensure bytes are sent
                if not expect_response:
                    # Give servo time to process + respond, then discard its reply
                    time.sleep(0.0015)
                    self.ser.reset_input_buffer()
            except Exception:
                pass

    def set_torque(self, s_id, enable):
        """Address 40: 1 = Enable, 0 = Disable"""
        data = [s_id, 0x04, 0x03, 40, 1 if enable else 0]
        self._send_packet(data)

    def set_position(self, s_id, pos):
        """Address 42: Goal Position with 0 speed/acceleration."""
        val = int(pos)
        # Length 0x07 covers Position (2 bytes) and Speed (2 bytes)
        data = [s_id, 0x07, 0x03, 0x2A, val & 0xFF, (val >> 8) & 0xFF, 0x00, 0x00]
        self._send_packet(data)

    def write_pid(self, s_id, p, i, d):
        """Writes P, D, I to addresses 21, 22, 23."""
        for addr, val in zip([21, 22, 23], [p, d, i]):
            data = [s_id, 0x04, 0x03, addr, int(val) & 0xFF]
            self._send_packet(data)
            time.sleep(0.005) 

    def read_status(self, s_id):
        """Reads position, speed, load, and temp (Starts at Address 42, reads 22 bytes)."""
        if not self.ser: return None
        try:
            data = [s_id, 0x04, 0x02, 42, 22]
            self._send_packet(data, expect_response=True)
            
            # Wait for the response to arrive
            time.sleep(0.003)
            resp = self.ser.read(28)
            if len(resp) >= 28 and resp[0] == 0xFF and resp[1] == 0xFF and resp[2] == s_id:
                db = resp[5:27]
                # Process load (bit 10 is direction)
                load_raw = db[18] | (db[19] << 8)
                cur_load = (load_raw & 0x3FF)
                if load_raw & 0x400: cur_load = -cur_load
                
                return {
                    "pos": db[14] | (db[15] << 8),
                    "temp": db[21],
                    "load": cur_load,
                    "speed": db[16] | (db[17] << 8)
                }
        except Exception:
            pass
        return None

