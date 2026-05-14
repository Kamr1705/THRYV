import serial
import csv

csv_filename = "uart.csv"

with serial.Serial("/dev/ttyUSB0", 115200, timeout=2) as ser:
    with open(csv_filename, mode='a', newline='') as file:
        writer = csv.writer(file)
        byte = ser.read(1)
        if byte == b'S':            
            data = ser.read(5)               
            print(list(data))
            writer.writerow(list(data))
            file.flush()