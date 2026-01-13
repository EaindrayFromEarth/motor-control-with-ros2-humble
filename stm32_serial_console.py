import time
import serial

DEV = "/dev/ttyACM0"
BAUD = 115200

def read_available(ser, max_ms=400):
    """Read lines for up to max_ms; print whatever arrives."""
    t_end = time.time() + max_ms/1000.0
    got_any = False
    while time.time() < t_end:
        line = ser.readline()  # uses timeout
        if not line:
            continue
        got_any = True
        try:
            s = line.decode(errors="replace").rstrip()
        except Exception:
            s = str(line)
        print("RX:", s)
    if not got_any:
        print("RX: (no data)")

def main():
    ser = serial.Serial(DEV, BAUD, timeout=0.1)
    print(f"Opened {DEV} @ {BAUD}")
    print("Type STM32 commands, e.g.:")
    print("  z")
    print("  e")
    print("  m 5 5")
    print("  m -5 -5")
    print("Ctrl+C to quit.")
    print()

    while True:
        try:
            cmd = input("> ").strip()
        except EOFError:
            # If the terminal closes stdin for some reason, exit cleanly
            print("\nEOF on stdin, exiting.")
            break

        if not cmd:
            continue

        # Send with CRLF exactly like your firmware expects
        ser.write((cmd + "\r\n").encode())
        time.sleep(0.05)

        # Print anything that comes back shortly after
        read_available(ser, max_ms=600)

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nBye.")
