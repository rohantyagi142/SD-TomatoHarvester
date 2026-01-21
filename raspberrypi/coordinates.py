import curses
import serial
import time

ser = serial.Serial('/dev/ttyACM0', 115200, timeout=0.01)

def main(stdscr):
    curses.cbreak()
    stdscr.nodelay(True)
    stdscr.clear()

    stdscr.addstr("Enter X Y Z coordinates, press ENTER to send.\n")
    stdscr.addstr("Example: 10 20 30\n")
    stdscr.addstr("Press Q to quit.\n\n")
    stdscr.refresh()

    input_buffer = ""

    while True:
        key = stdscr.getch()

        # Read serial response
        if ser.in_waiting:
            response = ser.readline().decode('utf-8').strip()
            stdscr.addstr(f"\nReceived <- {response}\n")
            stdscr.refresh()

        if key == -1:
            time.sleep(0.02)
            continue

        # Quit
        if key in (ord('q'), ord('Q')):
            break

        # Enter key → send COR command
        elif key in (10, 13):  # Enter
            parts = input_buffer.strip().split()
            if len(parts) == 3:
                cmd = f"COR {parts[0]} {parts[1]} {parts[2]}\n"
                ser.write(cmd.encode('utf-8'))
                stdscr.addstr(f"\nSent -> {cmd}")
            else:
                stdscr.addstr("\nInvalid input. Use: X Y Z\n")

            input_buffer = ""
            stdscr.addstr("\n> ")
            stdscr.refresh()

        # Backspace
        elif key in (curses.KEY_BACKSPACE, 127, 8):
            input_buffer = input_buffer[:-1]
            stdscr.addstr("\r> " + input_buffer + " ")
            stdscr.refresh()

        # Accept numbers, minus sign, space
        elif chr(key) in "0123456789- ":
            input_buffer += chr(key)
            stdscr.addstr(chr(key))
            stdscr.refresh()

        time.sleep(0.02)

curses.wrapper(main)
