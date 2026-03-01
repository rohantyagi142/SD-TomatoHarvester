import curses
import serial
import time

ser = serial.Serial('/dev/ttyACM0', 115200, timeout = 0.01)

def main(stdscr):
    curses.cbreak()
    stdscr.nodelay(True)
    stdscr.clear()
    stdscr.addstr("Press Enter to Calibrate.\n")
    stdscr.addstr("Press Q to quit.\n\n")
    stdscr.refresh()
    while True:
		key = stdscr.getch()
				
		# Read serial response
		if ser.in_waiting:
			response = ser.readline().decode('utf-8').strip()
		else:
			response = ""
		# Quit
		if key in (ord('q'), ord('Q')):
			break
				
		# Enter key → send CA command 
		elif key in (10,13): # Enter
			ser.write(b"CA\n")
			stdscr.addstr("\nCalibrating...\n")
			stdscr.refresh()		
							
		time.sleep(0.02)

curses.wrapper(main)
