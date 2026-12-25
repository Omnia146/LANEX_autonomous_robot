#!/usr/bin/env python3
"""Runs on the Pi (lanex service stopped): sends new firmware to the ESP32 over the normal UART wires.
  python3 esp32_uart_update.py lanex_base.bin [/dev/ttyAMA0]"""
import hashlib, sys, time
import serial
data = open(sys.argv[1], 'rb').read()
if data[:1] != b'\xe9':
    sys.exit('This is not an ESP32 program file.')
s = serial.Serial()
s.port = sys.argv[2] if len(sys.argv) > 2 else '/dev/ttyAMA0'
s.baudrate, s.timeout, s.dtr, s.rts = 115200, 0.2, False, False     # on USB: do not hold the ESP32 in reset
s.open()


def wait(test, seconds):
    """next line that begins with K or tells about the update"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        l = s.readline().decode('ascii', 'replace').strip()
        if test in l or l.startswith('# update'):
            return l
    return ''


time.sleep(0.5)                       # the motors must be stopped: no command for 0.3 s
s.reset_input_buffer()
info = ''
for _ in range(5):                    # opening the USB port may restart it: ask again
    s.write(b'\n?\n')
    info = wait('# LANEX', 2)
    if info:
        break
print(info or 'The ESP32 does not answer.')
if 'LANEX base v1' in info or not info:
    sys.exit('The ESP32 cannot be updated this way. Nothing was changed.')
s.write(b'F %d %s\n' % (len(data), hashlib.md5(data).hexdigest().encode()))
l = wait('K 0', 8)
if l != 'K 0':
    sys.exit('Not started: ' + (l or 'no answer'))
n = 0
while n < len(data):
    s.write(data[n:n + 1024])
    n = min(n + 1024, len(data))
    l = wait(f'K {n}', 5)
    if l != f'K {n}':
        sys.exit(f'Stopped at {n} of {len(data)}: {l or "no answer"}. The old firmware stays.')
print(wait('# update', 8))
time.sleep(3)
s.reset_input_buffer()
s.write(b'\n?\n')
print(wait('# LANEX', 4) or 'No answer after the restart.')
