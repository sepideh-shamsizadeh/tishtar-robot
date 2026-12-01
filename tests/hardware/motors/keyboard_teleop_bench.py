"""TISHTAR wheels-raised bench motor test.
Requires specifically built TISHTAR_BENCH_MODE=1 STM32 firmware.
NEVER use on the floor; obstacle protection is disabled for this experiment.
"""
import curses
import time
import serial

PORT = "/dev/ttyACM0"
BAUDRATE = 115200
PWM_INITIAL = 550
PWM_MAX = 650
PWM_STEP = 25
SEND_INTERVAL = 0.10   # Less than STM32's 500 ms command watchdog
MOTION_DURATION = 0.30 # Each key press expires automatically
LEFT_SIGN = 1          # Must check actual wheel direction
RIGHT_SIGN = 1


def main(stdscr):
    curses.curs_set(0)
    stdscr.timeout(20)
    pwm = PWM_INITIAL
    left = right = 0
    deadline = 0.0
    last_send = 0.0
    blocked = True
    clear_pending = False
    message = "ESTOP sent; press C to request clear"
    rx_buffer = bytearray()
    encoder_line = "No encoder telemetry yet"
    with serial.Serial(PORT, BAUDRATE, timeout=0, write_timeout=0.25, exclusive=True) as stm:
        def send(command):
            stm.write((command + "\r\n").encode("ascii"))

        def stop(emergency=False):
            nonlocal left, right, deadline
            left = right = 0
            deadline = 0.0
            send("ESTOP" if emergency else "STOP")

        try:
            stop(emergency=True)
            while True:
                now = time.monotonic()
                chunk = stm.read(min(stm.in_waiting, 2048))
                rx_buffer.extend(chunk)
                if len(rx_buffer) > 4096:
                    rx_buffer.clear()
                    blocked = True
                    stop(emergency=True)
                    message = "Serial buffer overflow: ESTOP"
                while b"\n" in rx_buffer:
                    raw, _, rest = rx_buffer.partition(b"\n")
                    rx_buffer = bytearray(rest)
                    line = raw.decode(errors="replace").strip()
                    if line.startswith(("STOP:", "ERR:", "OK:")):
                        message = line
                    if line == "OK:CLEAR":
                        if clear_pending:
                            blocked = False
                            clear_pending = False
                    elif line.startswith("ERR:") or (line.startswith("STOP:") and line != "STOP:user"):
                        blocked = True
                        clear_pending = False
                        left = right = 0
                        deadline = 0.0
                    if line.startswith("TEL,"):
                        fields = line.split(",")
                        if len(fields) == 11:
                            try:
                                encoder_line = "FL={} RL={} FR={} RR={} PWM={},{} LATCH={}".format(
                                    fields[3], fields[4], fields[5], fields[6],
                                    fields[8], fields[9], fields[10]
                                )
                                if int(fields[10]) != 0:
                                    blocked = True
                            except (ValueError, IndexError):
                                pass
                key = stdscr.getch()
                if key in (ord("q"), ord("Q")):
                    break
                elif key in (ord("x"), ord("X")):
                    blocked = True
                    clear_pending = False
                    stop(emergency=True)
                elif key == ord(" "):
                    stop()
                elif key in (ord("c"), ord("C")):
                    # Only an explicit clear request can release local ESTOP.
                    left = right = 0
                    deadline = 0.0
                    clear_pending = True
                    send("CLEAR")
                elif key in (ord("+"), ord("=")):
                    pwm = min(PWM_MAX, pwm + PWM_STEP)
                elif key == ord("-"):
                    pwm = max(0, pwm - PWM_STEP)
                elif not blocked:
                    commands = {
                        ord("w"): (pwm, pwm), ord("s"): (-pwm, -pwm),
                        ord("a"): (-pwm, pwm), ord("d"): (pwm, -pwm),
                        curses.KEY_UP: (pwm, pwm), curses.KEY_DOWN: (-pwm, -pwm),
                        curses.KEY_LEFT: (-pwm, pwm), curses.KEY_RIGHT: (pwm, -pwm),
                    }
                    if key in commands:
                        left, right = commands[key]
                        deadline = now + MOTION_DURATION
                        last_send = 0.0
                if deadline and now >= deadline:
                    stop()
                if not blocked and deadline and now - last_send >= SEND_INTERVAL:
                    send(f"V {left * LEFT_SIGN} {right * RIGHT_SIGN}")
                    last_send = now
                stdscr.erase()
                stdscr.addstr(0, 0, "TISHTAR - WHEELS-RAISED BENCH TEST ONLY")
                stdscr.addstr(1, 0, "ULTRASONIC PROTECTION DISABLED IN BENCH FIRMWARE")
                stdscr.addstr(3, 0, "W/A/S/D: motion | SPACE: stop | X: ESTOP | C: clear | Q: quit")
                stdscr.addstr(4, 0, "+/-: PWM (max 650) | Every press expires after 0.3s")
                stdscr.addstr(6, 0, f"PWM: {pwm}    Target L/R: {left},{right}    Blocked: {blocked}")
                stdscr.addstr(8, 0, f"STM32: {message}"[:curses.COLS-1])
                stdscr.addstr(10, 0, encoder_line[:curses.COLS-1])
                stdscr.refresh()
        finally:
            stop(emergency=True)


if __name__ == "__main__":
    curses.wrapper(main)
