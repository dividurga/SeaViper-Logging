import serial
import csv
import time
from datetime import datetime

# ==== USER SETTINGS ====
PORT = '/dev/tty.usbserial-2130'      
BAUD = 115200
CSV_FILE = 'test_highfreq.csv'
# ========================

ser = serial.Serial(PORT, BAUD, timeout=1)
time.sleep(2)  # allow serial to settle

# Create/open CSV file
with open(CSV_FILE, mode='w', newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['timestamp', 'raw'])

    print(f"Logging to {CSV_FILE} ... Press Ctrl+C to stop.\n")

    try:
        while True:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if not line:
                continue

            try:
                raw_val = int(line)
            except ValueError:
                # skip non-numeric junk
                continue

            timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
            writer.writerow([timestamp, raw_val])
            f.flush()

            print(f"{timestamp} | Raw={raw_val}")

    except KeyboardInterrupt:
        print("\nStopped logging.")
    finally:
        ser.close()
