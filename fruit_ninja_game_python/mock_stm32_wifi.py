"""
## mock wifi connection
$python mock_stm32_wifi.py
"""

import math, socket, struct, time

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setblocking(False)
t = 0.0

while True:
    # Simulate a sweeping slash across the screen at ~60 Hz
    x = 0.5 + 0.35 * math.sin(t * 2.5)
    y = 0.5 + 0.25 * math.cos(t * 1.8)
    is_slashing = 1
    sock.sendto(struct.pack("<ffB", x, y, is_slashing), ("127.0.0.1", 5005))

    # Listen for 1-byte haptic replies from the game engine
    try:
        data, _ = sock.recvfrom(16)
        haptic_id = struct.unpack("<B", data)[0]
        print(f"STM32 received haptic command: {haptic_id}")
    except BlockingIOError:
        pass

    t += 1 / 60
    time.sleep(1 / 60)