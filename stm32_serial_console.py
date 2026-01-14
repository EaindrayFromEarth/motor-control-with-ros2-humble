import time
import serial

DEV = "/dev/ttyACM0"
BAUD = 115200

def read_available(ser, max_ms=400):
    """Read lines for up to max_ms; print whatever arrives."""
    t_end = time.monotonic() + max_ms / 1000.0
    got_any = False
    while time.monotonic() < t_end:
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

def send_cmd(ser, cmd: str, post_sleep=0.02):
    """Send one command with CRLF and give firmware a moment."""
    ser.write((cmd + "\r\n").encode())
    if post_sleep:
        time.sleep(post_sleep)

def flush_input(ser):
    """Clear any buffered incoming data so the next RX is fresh."""
    try:
        ser.reset_input_buffer()
    except Exception:
        pass

def main():
    ser = serial.Serial(DEV, BAUD, timeout=0.1)
    print(f"Opened {DEV} @ {BAUD}")
    print("Type STM32 commands, e.g.:")
    print("  z")
    print("  e")
    print("  m 5 5")
    print("  m -5 -5")
    print("Timed run helper:")
    print("  r 10 10 2.0    (run 2.0 seconds, stop, then print encoder)")
    print("Ctrl+C to quit.\n")

    while True:
        try:
            cmd = input("> ").strip()
        except EOFError:
            print("\nEOF on stdin, exiting.")
            break

        if not cmd:
            continue

        parts = cmd.split()

        # New timed-run command:
        # r <m1> <m2> <seconds>
        if parts[0].lower() == "r":
            if len(parts) != 4:
                print("Usage: r <m1> <m2> <seconds>   e.g. r 10 10 2.0")
                continue

            try:
                m1 = float(parts[1])
                m2 = float(parts[2])
                secs = float(parts[3])
            except ValueError:
                print("Bad number. Usage: r <m1> <m2> <seconds>   e.g. r 10 10 2.0")
                continue

            flush_input(ser)

            # Optional: if you want, you can uncomment next line to always zero first:
            # send_cmd(ser, "z", post_sleep=0.05)

            send_cmd(ser, f"m {m1} {m2}", post_sleep=0.02)

            # Wait accurately using monotonic clock
            t_end = time.monotonic() + max(0.0, secs)
            while time.monotonic() < t_end:
                time.sleep(0.01)

            send_cmd(ser, "m 0 0", post_sleep=0.05)
            send_cmd(ser, "e", post_sleep=0.05)

            # Print anything that comes back
            read_available(ser, max_ms=800)
            continue

        # Default: send whatever the user typed
        send_cmd(ser, cmd, post_sleep=0.05)
        read_available(ser, max_ms=600)

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nBye.")
