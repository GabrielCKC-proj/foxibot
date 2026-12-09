import serial
import time

port = serial.Serial(port="/dev/ttyACM0", baudrate=115200, timeout=0.01)

frame=bytes.fromhex("AA000104090028235155")

for i in range(10):
    if port.is_open:
        port.write(frame)
    time.sleep(1)
port.close()