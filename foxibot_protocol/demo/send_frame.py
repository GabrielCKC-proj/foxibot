# Copyright 2026 Gabriel Cekici
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.


import time

import serial

port = serial.Serial(port='/dev/ttyACM0', baudrate=115200, timeout=0.01)

id_cmd = 2
angle = [4500, 9000, 18000]
crc = ['3F06', '4E4B', 'BDF6']

for i in range(len(angle)):

    frame = bytes.fromhex(f"AA000104{id_cmd:02X}00{angle[i].to_bytes(2, 'little').hex()}{crc[i]}")

    for j in range(10):
        if port.is_open:
            port.write(frame)
        time.sleep(1)
port.close()
