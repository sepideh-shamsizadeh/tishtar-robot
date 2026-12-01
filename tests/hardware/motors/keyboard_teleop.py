
import curses
import time
import serial

PORT = "/dev/ttyACM0"
BAUDRATE = 115200

PWM_INITIAL = 600
PWM_MAX = 900
PWM_STEP = 50

SEND_INTERVAL = 0.15
MOTION_DURATION = 0.8

# Verify physical direction during bench testing.
LEFT_SIGN = 1
RIGHT_SIGN = 1


def main(stdscr):
    curses.curs_set(0)
    stdscr.timeout(20)

    pwm = PWM_INITIAL
    left = right = 0
    deadline = 0.0
    last_send = 0.0

    blocked = True
    message = "Press C to enable"
    rx_buffer = bytearray()

    with serial.Serial(
        PORT,
        BAUDRATE,
        timeout=0,
        write_timeout=0.1,
        exclusive=True
    ) as stm:

        def send(command):
            stm.write((command + "\r\n").encode())

        def stop(emergency=False):
            nonlocal left, right, deadline

            left = right = 0
            deadline = 0.0
            send("ESTOP" if emergency else "STOP")

        try:
            stop(emergency=True)

            while True:
                now = time.monotonic()

                # Read STM32 telemetry and safety messages.
                rx_buffer.extend(
                    stm.read(stm.in_waiting)
                )

                while b"\n" in rx_buffer:
                    line, _, remaining = rx_buffer.partition(b"\n")
                    rx_buffer = bytearray(remaining)
                    line = line.decode(errors="replace").strip()

                    if line.startswith(("STOP:", "ERR:", "OK:")):
                        message = line

                    if line == "OK:CLEAR":
                        blocked = False

                    elif (
                        line.startswith("STOP:")
                        and line != "STOP:user"
                    ) or line.startswith("ERR:"):
                        blocked = True
                        left = right = 0
                        deadline = 0.0

                    if line.startswith("TEL,"):
                        fields = line.split(",")

                        if len(fields) == 11:
                            try:
                                distance = int(fields[2])
                                latched = int(fields[10])

                                if distance < 350 or latched:
                                    if not blocked:
                                        stop(emergency=True)
                                    blocked = True
                            except ValueError:
                                pass

                key = stdscr.getch()

                if key in (ord("q"), ord("Q")):
                    break

                elif key in (ord("x"), ord("X")):
                    blocked = True
                    stop(emergency=True)

                elif key == ord(" "):
                    stop()

                elif key in (ord("c"), ord("C")):
                    left = right = 0
                    deadline = 0.0
                    send("CLEAR")

                elif key in (ord("+"), ord("=")):
                    pwm = min(PWM_MAX, pwm + PWM_STEP)

                elif key == ord("-"):
                    pwm = max(0, pwm - PWM_STEP)

                elif not blocked:
                    commands = {
                        ord("w"): (pwm, pwm),
                        ord("s"): (-pwm, -pwm),
                        ord("a"): (-pwm, pwm),
                        ord("d"): (pwm, -pwm),
                        curses.KEY_UP: (pwm, pwm),
                        curses.KEY_DOWN: (-pwm, -pwm),
                        curses.KEY_LEFT: (-pwm, pwm),
                        curses.KEY_RIGHT: (pwm, -pwm),
                    }

                    if key in commands:
                        left, right = commands[key]
                        deadline = now + MOTION_DURATION

                # Stop when keyboard commands expire.
                if deadline and now >= deadline:
                    stop()

                # Refresh the STM32 watchdog during motion.
                if (
                    not blocked
                    and deadline
                    and now - last_send >= SEND_INTERVAL
                ):
                    send(
                        f"V {left * LEFT_SIGN} "
                        f"{right * RIGHT_SIGN}"
                    )
                    last_send = now

                stdscr.erase()
                stdscr.addstr(0, 0, "TISHTAR - Keyboard Teleoperation")
                stdscr.addstr(2, 0, "W/A/S/D or arrows: Move")
                stdscr.addstr(3, 0, "SPACE: Stop | X: Emergency stop")
                stdscr.addstr(4, 0, "+/-: PWM | C: Clear | Q: Quit")
                stdscr.addstr(6, 0, f"PWM setting: {pwm}")
                stdscr.addstr(7, 0, f"Target L/R: {left}, {right}")
                stdscr.addstr(8, 0, f"Blocked: {blocked}")
                stdscr.addstr(10, 0, f"STM32: {message}")
                stdscr.refresh()

        finally:
            stop(emergency=True)


if __name__ == "__main__":
    curses.wrapper(main)
