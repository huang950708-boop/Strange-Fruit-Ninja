"""Receive swing events from one STM32 TCP client at a time."""

import argparse
import socket

DIRECTIONS = {"LEFT", "RIGHT", "UP", "DOWN"}


# def receive(conn):
#     with conn.makefile("rb") as stream:
#         while line := stream.readline(128):
#             if not line.endswith(b"\n"):
#                 return
#             fields = line.decode("ascii", errors="replace").strip().split(",")
#             if len(fields) != 3 or fields[0] != "# SWING" or fields[2] not in DIRECTIONS:
#                 continue
#             if fields[1].isascii() and fields[1].isdigit():
#                 print(f"{fields[1]} ms  {fields[2]}", flush=True)

def receive(conn):
    buffer = b""

    while True:
        data = conn.recv(1024)

        if not data:
            print("Connection closed", flush=True)
            return

        buffer += data

        while b"\n" in buffer:
            line, buffer = buffer.split(b"\n", 1)

            message = line.decode(
                "ascii", errors="replace"
            ).strip()

            fields = message.split(",")

            if fields[0] == "# SWING" and len(fields) == 3:
                timestamp = int(fields[1])
                direction = fields[2]

                print(f"SWING: {timestamp} ms {direction}",
                    flush=True)

            elif fields[0] == "# ATT" and len(fields) == 6:
                timestamp = int(fields[1])

                qx, qy, qz, qw = map(float, fields[2:6])

                print(
                    f"ATT: {timestamp} ms "
                    f"x={qx:.4f} "
                    f"y={qy:.4f} "
                    f"z={qz:.4f} "
                    f"w={qw:.4f}",
                    flush=True
                )

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8002)
    args = parser.parse_args()
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("0.0.0.0", args.port))
        server.listen(1)
        print(f"Waiting for STM32 on TCP {args.port}", flush=True)
        while True:
            connection, address = server.accept()
            with connection:
                print(f"Connected: {address[0]}", flush=True)
                try:
                    receive(connection)
                except ConnectionError:
                    pass
            print("Disconnected; waiting for STM32", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
