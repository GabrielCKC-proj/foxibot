import serial
import time

port = serial.Serial(port="/dev/ttyACM0", baudrate=115200, timeout=0.01)

id_cmd = 2
angle = [4500, 9000, 18000]
crc = ["3F06", "4E4B", "BDF6"]

for i in range(len(angle)):

    frame=bytes.fromhex(f"AA000104{id_cmd:02X}00{angle[i].to_bytes(2, 'little').hex()}{crc[i]}")

    for j in range(10):
        if port.is_open:
            port.write(frame)
        time.sleep(1)
port.close()