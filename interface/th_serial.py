from __future__ import annotations
from types import TracebackType
from typing import Type, Optional
from serial import Serial
from time import sleep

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
        self._busy = False
        return True

    def ack_received(self) -> bool:
        """
        Check if ack was received, if it was received, set status to not busy
        """
        
        if not self._busy:
            return False

        if not self.serial_conn.in_waiting:
            return False

        response: str = self.serial_conn.readline().decode('utf-8').strip()
        if response != "ACK":
            print(f"Warning, waiting for ACK but got '{response}' instead.")
            return False

        self._busy = False
        return True