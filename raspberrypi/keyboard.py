import curses
import serial
import time

ser = serial.Serial('/dev/ttyACM0', 115200)

def main(stdscr):
    curses.cbreak()
    stdscr.nodelay(True)
    stdscr.clear()
    stdscr.addstr("Use WASDZX to move, space to close, Q to quit.\n")
    stdscr.refresh()

    while True:
        key = stdscr.getch()

        if key == ord('w'):
            ser.write(b"RY 1000\n")
        elif key == ord('s'):
            ser.write(b"FY 1000\n")
        elif key == ord('a'):
            ser.write(b"FX 1000\n")
        elif key == ord('d'):
            ser.write(b"RX 1000\n")
        elif key == ord('z'):
            ser.write(b"FZ 1000\n")
        elif key == ord('x'):
            ser.write(b"RZ 1000\n")
        elif key == ord(' '):
            ser.write(b"ARM \n")
        elif key == ord('q'):
            break

        time.sleep(0.02)

curses.wrapper(main)
