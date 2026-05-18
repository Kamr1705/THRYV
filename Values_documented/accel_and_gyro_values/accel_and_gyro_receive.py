import serial
import struct
import csv
import pandas as pd
import matplotlib.pyplot as plt

def collect_data(port="/dev/ttyUSB0", baud=115200, samples=200):
    print(f"Connecting to {port}...")
    with serial.Serial(port, baud, timeout=2) as ser:
        with open("/home/kamali/ESP-IDF/Values_documented/accel_and_gyro_values/imu_values", mode='w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(["Timestamp", "ax", "ay", "az", "gx", "gy", "gz"])

            count = 0
            while count < samples:
                byte = ser.read(1)
                if byte == b'\xAA':
                    # Read 28 bytes (Time + 3 Accel floats + 3 Gyro floats)
                    data = ser.read(28)
                    if len(data) == 28:
                        vals = struct.unpack('<Iffffff', data)
                        ts_sec = vals[0] / 1000.0
                        
                        writer.writerow([ts_sec, *vals[1:]])
                        file.flush()
                        
                        print(f"[{count}] Time: {ts_sec:.3f}s | Accel: {vals[1]:.2f}, {vals[2]:.2f}, {vals[3]:.2f}")
                        count += 1

    print(f"Done!")

def plot_data():
    df = pd.read_csv("/home/kamali/ESP-IDF/Values_documented/accel_and_gyro_values/imu_values")
    
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 10), sharex=True)

    # Plot Accel
    ax1.plot(df['Timestamp'], df['ax'], label='Ax', color='r')
    ax1.plot(df['Timestamp'], df['ay'], label='Ay', color='g')
    ax1.plot(df['Timestamp'], df['az'], label='Az', color='b')
    ax1.set_title('Accelerometer Data (g)')
    ax1.legend()
    ax1.grid(True)

    # Plot Gyro
    ax2.plot(df['Timestamp'], df['gx'], label='Gx', color='r')
    ax2.plot(df['Timestamp'], df['gy'], label='Gy', color='g')
    ax2.plot(df['Timestamp'], df['gz'], label='Gz', color='b')
    ax2.set_title('Gyroscope Data (dps)')
    ax2.set_xlabel('Time (seconds)')
    ax2.legend()
    ax2.grid(True)

    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    collect_data()
    plot_data()