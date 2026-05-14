import serial
import struct
import csv

def collect_data(port="/dev/ttyUSB0", baud=115200, samples=200):
    with serial.Serial("/dev/ttyUSB0", 115200, timeout=2) as ser:
        with open("accel_values_log.csv", mode='w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(["Timestamp", "x", "y", "z"])

            count = 0
            while count < 200:
                byte = ser.read(1)
                if byte == b'\xAA':
                    data = ser.read(16)
                    if len(data) == 16:
                        ts, x, y, z = struct.unpack('<Ifff', data)
                        print(f"[{count}] Time: {ts/1000:.4f} X:{x:.4f}  Y:{y:.4f}  Z:{z:.4f}")
                        writer.writerow([ts/1000, x, y, z])
                        file.flush()
                        count += 1
        
            print("Done — 200 samples collected. Exiting.")

import pandas as pd
import matplotlib.pyplot as plt

def plot_accel_data(filename="accel_values_log.csv"):
    print("Generating Plot...")
    df = pd.read_csv(filename)
    plt.figure(figsize=(10, 6))
        
    time_sec = df['Timestamp']
        
    plt.plot(time_sec, df['x'], label='X-Axis', color='red')
    plt.plot(time_sec, df['y'], label='Y-Axis', color='green')
    plt.plot(time_sec, df['z'], label='Z-Axis', color='blue')
        
    plt.title('LSM6DSO Accelerometer Data')
    plt.xlabel('Time (seconds)')
    plt.ylabel('Acceleration (g)')
    plt.legend()
    plt.grid(True)
    plt.show() 

if __name__ == "__main__":
    collect_data()       # Step 1: Run the serial loop
    plot_accel_data()

