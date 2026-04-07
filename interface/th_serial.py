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
        if not self.serial_conn.writable():
            return False
        
        self.serial_conn.write(msg.encode())
        return True
        

    def await_ack(self) -> bool:
        try:
            while not self.serial_conn.in_waiting:
                sleep(0.1)
        except Exception as e:
            raise e

        response: str = self.serial_conn.readline().decode('utf-8').strip()
        return response == "ACK"