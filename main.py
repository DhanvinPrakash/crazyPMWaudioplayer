import machine
import uos
import utime
import struct
import _thread
from machine import Pin, I2C, SPI, PWM

print("--- DUAL-CORE STEREO AUDIO ENGINE BOOTING ---")

# ─────────────────────────────────────────────
#  PIN CONFIGURATION
# ─────────────────────────────────────────────
LCD_SDA_PIN   = 0
LCD_SCL_PIN   = 1
LCD_I2C_ADDR  = 0x27   
LCD_I2C_ID    = 0      

SD_SCK_PIN    = 10
SD_MOSI_PIN   = 11
SD_MISO_PIN   = 12
SD_CS_PIN     = 15

AUDIO_R_PIN   = 18
AUDIO_L_PIN   = 19

BTN_PREV_PIN  = 20
BTN_PLAY_PIN  = 21
BTN_NEXT_PIN  = 22
MUSIC_DIR     = "/MUSIC FILES"

# ─────────────────────────────────────────────
#  SHARED INTER-CORE MEMORY BUFFER
# ─────────────────────────────────────────────
BUFFER_SIZE = 1024
audio_buffer = bytearray(BUFFER_SIZE)
buffer_ready = False
thread_running = True
track_changed = False

# ─────────────────────────────────────────────
#  LCD DRIVER
# ─────────────────────────────────────────────
class LCD16x2:
    def __init__(self, i2c, addr=0x27):
        self.i2c   = i2c
        self.addr  = addr
        self.bl    = 0x08  
        self._init()

    def _write_byte(self, data):
        self.i2c.writeto(self.addr, bytes([data | self.bl]))

    def _pulse(self, data):
        self._write_byte(data | 0x04)  
        utime.sleep_us(1)
        self._write_byte(data & ~0x04) 
        utime.sleep_us(50)

    def _send_nibble(self, nibble, mode):
        high = (nibble & 0xF0) | mode
        self._pulse(high)

    def _send_byte(self, data, mode):
        self._send_nibble(data & 0xF0, mode)
        self._send_nibble((data << 4) & 0xF0, mode)

    def _init(self):
        utime.sleep_ms(50)
        for _ in range(3):
            self._send_nibble(0x30, 0)
            utime.sleep_ms(5)
        self._send_nibble(0x20, 0)  
        utime.sleep_ms(1)
        self._send_byte(0x28, 0)     
        self._send_byte(0x0C, 0)     
        self._send_byte(0x06, 0)     
        self.clear()

    def clear(self):
        self._send_byte(0x01, 0)
        utime.sleep_ms(2)

    def print_line(self, text, row):
        self.set_cursor(0, row)
        truncated = text[:16]
        padded = truncated + " " * (16 - len(truncated))
        self.write(padded)

    def set_cursor(self, col, row):
        row_offset = [0x00, 0x40]
        self._send_byte(0x80 | (col + row_offset[row]), 0)

    def write(self, text):
        for ch in text:
            self._send_byte(ord(ch), 1)

# ─────────────────────────────────────────────
#  SD CARD DRIVER (PROVEN WORKING VERSION)
# ─────────────────────────────────────────────
class SDCard:
    CMD_TIMEOUT = 500  # Increased for slower SPI and more patience

    def __init__(self, spi, cs):
        self.spi = spi
        self.cs  = cs
        self.cs.value(1)
        self.block_size = 512
        self._init_card()

    def _cmd(self, cmd, arg, crc=0x01, final=0, release=True, skip1=False):
        self.cs.value(0)
        self.spi.write(bytes([0x40 | cmd, arg >> 24, (arg >> 16) & 0xFF, (arg >> 8) & 0xFF, arg & 0xFF, crc]))
        if skip1:
            self.spi.read(1, 0xFF)
        for _ in range(self.CMD_TIMEOUT):
            r = self.spi.read(1, 0xFF)[0]
            if not (r & 0x80):
                break
        else:
            self.cs.value(1)
            raise OSError("SD timeout cmd%d" % cmd)
        if final:
            self.spi.read(final, 0xFF)
        if release:
            self.cs.value(1)
            self.spi.read(1, 0xFF)
        return r

    def _init_card(self):
        self.spi.init(baudrate=400000, polarity=0, phase=0)
        # Longer clock sequence to fully initialize SD card
        self.spi.read(20, 0xFF)
        utime.sleep_ms(200)  # Longer wait before first command
        if self._cmd(0, 0, 0x95) != 1:
            raise OSError("SD: no response to CMD0")
        utime.sleep_ms(10)
        r = self._cmd(8, 0x01AA, 0x87, final=4)
        self.card_type = 2 if r == 1 else 1
        utime.sleep_ms(10)

        for _ in range(1000):
            self._cmd(55, 0)
            r = self._cmd(41, 0x40000000 if self.card_type == 2 else 0)
            if r == 0:
                break
            utime.sleep_ms(1)
        else:
            raise OSError("SD: ACMD41 timeout")

        if self.card_type == 2:
            self._cmd(58, 0, release=False, final=0)
            ocr = self.spi.read(4, 0xFF)
            self.cs.value(1)
            self.spi.read(1, 0xFF)
            if ocr[0] & 0x40:
                self.card_type = 3  
        self._cmd(16, 512)
        # Use 5MHz for very stable data reading
        self.spi.init(baudrate=5000000, polarity=0, phase=0)

    def readblocks(self, block_num, buf):
        nblocks = len(buf) // 512
        addr = block_num if self.card_type == 3 else block_num * 512
        if nblocks == 1:
            if self._cmd(17, addr, release=False) != 0:
                self.cs.value(1)
                raise OSError("SD read error")
            self._read_block(buf)
        else:
            if self._cmd(18, addr, release=False) != 0:
                self.cs.value(1)
                raise OSError("SD multi-read error")
            offset = 0
            for _ in range(nblocks):
                self._read_block(memoryview(buf)[offset:offset+512])
                offset += 512
            self._cmd(12, 0, skip1=True)
        return 0

    def _read_block(self, buf):
        for attempt in range(self.CMD_TIMEOUT):
            tok = self.spi.read(1, 0xFF)[0]
            if tok == 0xFE:
                break
            utime.sleep_us(500)  # Increased delay - give SD more time
        else:
            self.cs.value(1)
            raise OSError("SD: no data token")
        
        utime.sleep_us(100)
        self.spi.readinto(buf, 0xFF)
        utime.sleep_us(100)
        self.spi.read(2, 0xFF)  
        utime.sleep_us(50)
        self.cs.value(1)
        self.spi.read(1, 0xFF)

    def ioctl(self, op, arg):
        if op == 4: return 0
        if op == 5: return self.block_size
        return None

# ─────────────────────────────────────────────
#  CORE 1: AUDIO PLAYBACK THREAD
# ─────────────────────────────────────────────
def core1_audio_thread():
    global buffer_ready, audio_buffer, thread_running, track_changed
    
    pwm_r = PWM(Pin(AUDIO_R_PIN))
    pwm_l = PWM(Pin(AUDIO_L_PIN))
    
    pwm_r.freq(125000)
    pwm_l.freq(125000)
    
    pwm_r.duty_u16(32768)
    pwm_l.duty_u16(32768)
    
    # 2x faster: 125us / 2 = 62.5us
    delay_us = int((1000000 // 8000) / 2.0)
    print("[CORE 1] Audio Thread Online @ 2x Speed.")
    
    while thread_running:
        if buffer_ready:
            local_buffer = audio_buffer
            buffer_ready = False 
            
            for i in range(0, len(local_buffer), 2):
                if track_changed:
                    break
                    
                sample = struct.unpack_from('<h', local_buffer, i)[0]
                scaled_sample = sample >> 1
                duty = scaled_sample + 32768
                
                pwm_r.duty_u16(duty)
                pwm_l.duty_u16(duty)
                
                utime.sleep_us(delay_us)
        else:
            utime.sleep_us(10)
            
    pwm_r.duty_u16(32768)
    pwm_l.duty_u16(32768)
    pwm_r.deinit()
    pwm_l.deinit()

# ─────────────────────────────────────────────
#  BUTTON CONFIG
# ─────────────────────────────────────────────
class Button:
    def __init__(self, pin_num):
        self.pin = Pin(pin_num, Pin.IN, Pin.PULL_UP)
        self._last = 1
    def pressed(self):
        val = self.pin.value()
        if val == 0 and self._last == 1:
            utime.sleep_ms(50) 
            self._last = val
            return True
        self._last = val
        return False

# ─────────────────────────────────────────────
#  MAIN EXECUTION
# ─────────────────────────────────────────────
def list_wav_files(directory):
    try:
        files = uos.listdir(directory)
    except OSError:
        return []
    return sorted([f for f in files if f.lower().endswith('.wav') and not f.startswith('._')])

def parse_wav_header(f):
    header = f.read(44)
    if header[:4] != b'RIFF' or header[8:12] != b'WAVE':
        raise ValueError("Not a standard clean WAV layout")
    f.seek(12)
    while True:
        chunk_id = f.read(4)
        if not chunk_id:
            raise ValueError("No data segment")
        chunk_size = struct.unpack('<I', f.read(4))[0]
        if chunk_id == b'data':
            return f.tell()
        f.seek(chunk_size, 1)

def main():
    global audio_buffer, buffer_ready, track_changed
    
    i2c = I2C(LCD_I2C_ID, sda=Pin(LCD_SDA_PIN), scl=Pin(LCD_SCL_PIN), freq=400000)
    lcd = LCD16x2(i2c, LCD_I2C_ADDR)
    lcd.print_line("Booting Stereo", 0)

    spi = SPI(1, baudrate=400000, polarity=0, phase=0, sck=Pin(SD_SCK_PIN), mosi=Pin(SD_MOSI_PIN), miso=Pin(SD_MISO_PIN))
    cs  = Pin(SD_CS_PIN, Pin.OUT, value=1)
    
    # CRITICAL: Give SD card maximum time to power up and stabilize
    print("[BOOT] Waiting for SD card power stabilization...")
    utime.sleep_ms(3000)  # 3 full seconds for maximum compatibility
    print("[BOOT] SD card ready")

    try:
        print("[BOOT] Initializing SD card...")
        sd = SDCard(spi, cs)
        print("[BOOT] Mounting SD card...")
        uos.mount(sd, '/MUSIC FILES')
        print("[BOOT] SD card mounted successfully!")
    except Exception as e:
        print(f"[ERROR] SD Mount failed: {e}")
        lcd.print_line("SD Mount Error", 0)
        lcd.print_line(str(e)[:16], 1)
        return

    tracks = list_wav_files(MUSIC_DIR)
    if not tracks:
        lcd.print_line("No Tracks Found", 0)
        print("[ERROR] No WAV files found in /MUSIC FILES")
        return

    print(f"[BOOT] Found {len(tracks)} tracks")
    _thread.start_new_thread(core1_audio_thread, ())

    btn_prev = Button(BTN_PREV_PIN)
    btn_play = Button(BTN_PLAY_PIN)
    btn_next = Button(BTN_NEXT_PIN)
    
    track_idx = 0
    playing = True
    paused = False
    f = None

    def start_track(idx):
        nonlocal f, paused
        if f: f.close()
        track_changed = True
        utime.sleep_ms(10)
        
        print(f"[PLAY] Track: {tracks[idx]} @ 2x Speed")
        lcd.clear()
        lcd.print_line(tracks[idx][:16], 0)
        lcd.print_line(f"Track {idx+1}/{len(tracks)}", 1)
        
        f = open(MUSIC_DIR + '/' + tracks[idx], 'rb')
        data_offset = parse_wav_header(f)
        f.seek(data_offset)
        track_changed = False
        paused = False

    start_track(track_idx)

    while True:
        if playing and not paused and not track_changed:
            if not buffer_ready:
                chunk = f.read(BUFFER_SIZE)
                if not chunk:
                    track_idx = (track_idx + 1) % len(tracks)
                    start_track(track_idx)
                    continue
                
                audio_buffer[:len(chunk)] = chunk
                buffer_ready = True

        if btn_play.pressed():
            paused = not paused
            lcd.print_line("Paused" if paused else "Playing...", 1)

        if btn_next.pressed():
            track_idx = (track_idx + 1) % len(tracks)
            start_track(track_idx)

        if btn_prev.pressed():
            track_idx = (track_idx - 1) % len(tracks)
            start_track(track_idx)

        utime.sleep_ms(2)

if __name__ == "__main__":
    main()
