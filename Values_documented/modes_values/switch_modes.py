import serial
import struct
import csv
import pandas as pd
import matplotlib.pyplot as plt

def collect_data(port="/dev/ttyUSB0", baud=115200, samples=200):
    with serial.Serial(port, baud, timeout=2) as ser:
        with open("/home/kamali/ESP-IDF/Values_documented/modes_values/modesdata", mode='w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(["Mode", "Timestamp", "ax", "ay", "az", "gx", "gy", "gz"])

            count = 0
            while count < samples:
                byte = ser.read(1)
                if not byte: continue

                if byte == b'\xA1':
                    data = ser.read(16)
                    if len(data) == 16:
                        vals = struct.unpack('<Ifff', data)
                        writer.writerow([1, vals[0]/1000.0, vals[1], vals[2], vals[3], 0, 0, 0])
                        print(f"[{count}] Mode 1 (Accel): {vals[1]:.3f}, {vals[2]:.3f}, {vals[3]:.3f}")
                        count += 1

                elif byte == b'\xA2':
                    data = ser.read(28)
                    if len(data) == 28:
                        vals = struct.unpack('<Iffffff', data)
                        writer.writerow([2, vals[0]/1000.0, *vals[1:]])
                        print(f"[{count}] Mode 2 (Both) Accel: {vals[1]:.2f} | Gyro: {vals[4]:.2f}")
                        count += 1
                
                file.flush()

def plot_data():
    df = pd.read_csv("/home/kamali/ESP-IDF/Values_documented/modes_values/modesdata")
    fig, (ax_accel, ax_gyro) = plt.subplots(2, 1, figsize=(10, 8), sharex=True)

    ax_accel.plot(df['Timestamp'], df['ax'], label='X', color='red')
    ax_accel.plot(df['Timestamp'], df['ay'], label='Y', color='green')
    ax_accel.plot(df['Timestamp'], df['az'], label='Z', color='blue')
    ax_accel.set_title('Accelerometer (g)')
    ax_accel.legend()
    ax_accel.grid(True)

    if (df['Mode'] == 2).any():
        ax_gyro.plot(df['Timestamp'], df['gx'], label='X', color='red')
        ax_gyro.plot(df['Timestamp'], df['gy'], label='Y', color='green')
        ax_gyro.plot(df['Timestamp'], df['gz'], label='Z', color='blue')
        ax_gyro.set_title('Gyroscope (dps)')
        ax_gyro.legend()
        ax_gyro.grid(True)
    else:
        ax_gyro.text(0.5, 0.5, 'No Gyro Data', ha='center')

    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    collect_data()
    plot_data()