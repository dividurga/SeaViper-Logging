import serial
import csv
import time

# ==== USER SETTINGS ====
PORT = '/dev/tty.usbserial-2130'
BAUD = 115200
CSV_FILE = 'test_25_nov_calib_2_3_67.csv'
FLUSH_INTERVAL = 1.0   # seconds between file flushes
# ========================

ser = serial.Serial(PORT, BAUD, timeout=0.1)
time.sleep(2)  # allow serial to settle

print(f"Logging to {CSV_FILE} ... Press Ctrl+C to stop.\n")

with open(CSV_FILE, mode='w', newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['esp_micros', 'raw', 'pulse'])

    buffer = []
    last_flush = time.time()

    try:
        while True:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if not line:
                continue
            
            # skip separators or invalid lines
            if line.startswith("--- END OF"):
                continue

            # expected ESP output format: "<micros>,<raw>,<pulse>"
            parts = line.split(',')
            if len(parts) != 3:
                continue

            try:
                esp_micros = int(parts[0].strip())
                raw_val = int(parts[1].strip())
                pulse_val = int(parts[2].strip())  # can be negative
            except ValueError:
                continue

            # ✅ include pulse_val when saving
            buffer.append([esp_micros, raw_val, pulse_val])

            # flush buffer periodically
            if time.time() - last_flush >= FLUSH_INTERVAL:
                if buffer:
                    writer.writerows(buffer)
                    buffer.clear()
                    f.flush()
                    last_flush = time.time()

    except KeyboardInterrupt:
        print("\nStopped logging.")
    finally:
        if buffer:
            writer.writerows(buffer)
            f.flush()
        ser.close()
        print(f"[INFO] Data saved to {CSV_FILE}")
