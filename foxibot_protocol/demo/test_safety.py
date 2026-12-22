import binascii
import time

import serial

PORT = "/dev/ttyACM0"
HEARTBEAT_PERIOD_S = 0.2

# Réglages à changer selon le test
SEND_HEARTBEAT = True
SEND_ARM = True
SEND_SERVO = True
HEARTBEAT_STOP_S = 10.0 # arrêt des heartbeats après 5 s (test 4)


def build_frame(msg_type, msg_version, msg_len, payload):
    # TODO : même construction que dans send_frame.py
    # 0xAA + en-tête + payload + CRC
    body = bytes([msg_type, msg_version, msg_len])+payload
    crc = binascii.crc_hqx(body, 0xFFFF)
    return b'\xAA' + body + crc.to_bytes(2, 'little')


def build_heartbeat():
    hb = build_frame(2, 1, len(b""), b"") # 2 = heartbeat_type and 1 = heartbeat_version
    return hb

def build_arm(state):
    return build_frame(1,1,len(bytes([state])), bytes([state])) # 1 = arm_type and 1 = arm_version

def build_servo(servo_id, sens, angle):
    return build_frame(0, 1, len(bytes([servo_id, sens]) + angle.to_bytes(2, "little", signed=True)), bytes([servo_id, sens]) + angle.to_bytes(2, "little", signed=True))
    

def main():
    
    with serial.Serial(PORT, 115200, timeout=0.05) as ser:
        start = time.monotonic()
        last_heartbeat = 0.0
        arm_sent = False
        servo_sent = False
        

        while True:
            
            now = time.monotonic()
            elapsed = now - start

            if SEND_HEARTBEAT and elapsed < HEARTBEAT_STOP_S and now - last_heartbeat >= HEARTBEAT_PERIOD_S :
                ser.write(build_heartbeat())
                print("hb", build_heartbeat().hex(" "))
                last_heartbeat = now
            if SEND_ARM and elapsed > 1 and not arm_sent:
                ser.write(build_arm(1))
                print("as", build_arm(1).hex(" "))

                arm_sent = True

            if SEND_SERVO and elapsed > 2 and not servo_sent and arm_sent:
                ser.write(build_servo(2, 0, 12000))
                print("cmd", build_servo(2, 0, 12000))
                servo_sent = True
            

            data = ser.read(64)
            if data:
                print(f"{elapsed:.2f}s  {data.hex(' ')}")


if __name__ == "__main__":
    main()