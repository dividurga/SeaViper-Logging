import serial
import time
import threading
import re
import queue
import csv
import sys
import termios
import tty
import select

# === CONFIG ===
PORT = '/dev/tty.usbserial-2130'   
BAUD = 115200

ser = serial.Serial(PORT, BAUD, timeout=0.05)
time.sleep(2)
ser.reset_input_buffer()

# === REGEX PARSER ===
CSA_RE = re.compile(
    r'CSA_MEAN_mV=([0-9.]+),\s*RMS_mV=([0-9.]+),\s*AC_RMS_mV=([0-9.]+),\s*'
    r'COUNT=(\d+),\s*MIN_mV=(\d+|NA),\s*MAX_mV=(\d+|NA)'
)

rx_q = queue.Queue()
LOG_TO_CSV = False
CSV_PATH = 'csa_log.csv'

csv_file = None
csv_writer = None
if LOG_TO_CSV:
    csv_file = open(CSV_PATH, 'a', newline='')
    csv_writer = csv.DictWriter(csv_file,
        fieldnames=['t_sec', 'mean_mV', 'rms_mV', 'ac_rms_mV', 'count', 'min_mV', 'max_mV', 'note'])
    if csv_file.tell() == 0:
        csv_writer.writeheader()

# === PARSE FUNCTION ===
def parse_csa(line_text: str):
    m = CSA_RE.search(line_text)
    if not m:
        return None
    return {
        'mean_mV': float(m.group(1)),
        'rms_mV': float(m.group(2)),
        'ac_rms_mV': float(m.group(3)),
        'count': int(m.group(4)),
        'min_mV': None if m.group(5) == 'NA' else int(m.group(5)),
        'max_mV': None if m.group(6) == 'NA' else int(m.group(6)),
    }

# === SERIAL READER THREAD ===
def reader():
    while ser.is_open:
        try:
            line = ser.readline()
            if not line:
                continue
            txt = line.decode(errors='ignore').strip()
            if not txt:
                continue
            print("[RX]", txt)
            rec = parse_csa(txt)
            if rec:
                rx_q.put(rec)
                if LOG_TO_CSV:
                    csv_writer.writerow({
                        't_sec': time.time(), **rec, 'note': 'STOP'
                    })
                    csv_file.flush()
        except Exception as e:
            print("[RX ERR]", e)
            break

threading.Thread(target=reader, daemon=True).start()

# === KEYBOARD HANDLING (Mac-safe, raw terminal input) ===
def get_key():
    """Non-blocking single key read."""
    dr, _, _ = select.select([sys.stdin], [], [], 0)
    if dr:
        return sys.stdin.read(1)
    return None

def setup_terminal():
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    return fd, old_settings

def restore_terminal(fd, old_settings):
    termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

# === MAPPING ===
key_map = {
    ' ': 0, '0': 0,
    'a': 5, 'w': 6, 'd': 7, 's': 8,
    'j': 9, 'i': 10, 'l': 11, 'k': 12,
    'p': 13, '[': 14, 'e': 17, 'r': 18, ']': 19, ';': 20,
    'u': 250
}

print("Use keys; Ctrl-C quits. Space/0 sends STOP (robot prints CSA line).")

def send_byte(val: int):
    ser.write(bytes([val]))
    print(f"[TX] {val}")

# === MAIN LOOP ===
fd, old = setup_terminal()
try:
    while True:
        key = get_key()
        if key:
            if key in key_map:
                val = key_map[key]
                send_byte(val)
                if val == 0:
                    try:
                        rec = rx_q.get(timeout=2.0)
                        print(f"[CSA] mean={rec['mean_mV']:.1f} mV, rms={rec['rms_mV']:.1f} mV, "
                              f"ac_rms={rec['ac_rms_mV']:.1f} mV, count={rec['count']}, "
                              f"min={rec['min_mV']}, max={rec['max_mV']}")
                    except queue.Empty:
                        print("[CSA] No CSA line received (timeout).")
            elif key == '\x1b':  # ESC
                print("Exiting...")
                break
        time.sleep(0.05)
except KeyboardInterrupt:
    print("\n[CTRL-C] Exiting...")
finally:
    restore_terminal(fd, old)
    if ser.is_open:
        ser.close()
    if LOG_TO_CSV and csv_file:
        csv_file.close()