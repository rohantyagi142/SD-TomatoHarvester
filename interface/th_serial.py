from __future__ import annotations
from types import TracebackType
from typing import Type, Optional
from serial import Serial

X_STEP_MAX: int = 38500
Y_STEP_MAX: int = 105000
Z_STEP_MAX: int = 81500

class TH_Serial:
    
    def __init__(self, port: str, baudrate: int = 115200):
        self.port: str = port 
        self.baudrate: int = baudrate
        self.serial_conn: Optional[Serial] = None
        self._busy: bool = None

    def __enter__(self) -> TH_Serial:
        self.serial_conn = Serial(self.port, self.baudrate, timeout=1)
        return self

    def __exit__(
        self,
        exc_type: Optional[Type[BaseException]],
        exc_val: Optional[BaseException],
        exe_tb: Optional[TracebackType],
    ) -> None:
        self.serial_conn.close()

    def move(self, x: int, y: int, z: int) -> bool:
        if x < 0 or y < 0 or z < 0:
            return False
        if x > X_STEP_MAX or y > Y_STEP_MAX or z > Z_STEP_MAX:
            return False
        self.send(f"CO {x} {y} {z}")
        return True

    def home(self) -> None:
        self.send("HOME ")

    def send(self, msg: str) -> bool:
        """
        Sends a command and blocks until the ACK response is received.
        :returns: True if the port is writable and the command was sent, false otherwise.
        """
        if self._busy:
            return False

        if not self.serial_conn.writable():
            return False
        
        self.serial_conn.write(msg.encode())
        self._busy = True
        return True

    def fin_received(self) -> bool:
        """
        Check if fin was received, if it was received, set status to not busy
        """
        
        if not self._busy:
            return False

        if not self.serial_conn.in_waiting:
            return False

        response: str = self.serial_conn.readline().decode('utf-8').strip()
        if response == "ACK":
            return False
        if response != "FIN":
            print(f"Warning, waiting for FIN but got '{response}' instead.")
            return False

        self._busy = False
        return True