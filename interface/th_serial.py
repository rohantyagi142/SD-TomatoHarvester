from __future__ import annotations
from types import TracebackType
from typing import Type, Optional
from serial import Serial
from threading import Thread, Event, Lock
from time import sleep

X_STEP_MAX: int = 38500
Y_STEP_MAX: int = 105000
Z_STEP_MAX: int = 81500

class TH_Serial:
    
    def __init__(self, port: str, baudrate: int = 115200):
        self.port: str = port 
        self.baudrate: int = baudrate
        self.serial_conn: Optional[Serial] = None

        # Threading variables
        self.run: Event = Event()
        self.lock: Lock = Lock()
        self.cmd_thread: Optional[Thread] = None

        self._cmd_idx: int = 0
        self._cmd_list: list[str] = []

    def __enter__(self) -> TH_Serial:
        self.run.set()
        # self.serial_conn = Serial(self.port, self.baudrate, timeout=1)

        return self

    def __exit__(
        self,
        exc_type: Optional[Type[BaseException]],
        exc_val: Optional[BaseException],
        exe_tb: Optional[TracebackType],
    ) -> None:
        self.run.clear()
        if self.cmd_thread is not None and self.cmd_thread.is_alive():
            self.cmd_thread.join()
        self.serial_conn.close()

    def is_busy(self) -> bool:
        """
        Returns true if there is a thread currently executing commands.
        """
        
        return self.cmd_thread is not None and self.cmd_thread.is_alive()

    def execute_cmds(self, cmd_list: list[str]) -> bool:
        """
        Sets the execution queue and starts a thread to execute each command and wait for responses.
        """
        
        if self.is_busy():
            return False
        with self.lock:
            self._cmd_list = cmd_list
        self.cmd_thread = Thread(target=self.cmd_thread_func)
        self.cmd_thread.start()
        return True

    def cmd_thread_func(self) -> None:
        """
        Thread that is created and run whenever new serial commands are added to the execution queue.
        Executes each command in the execution queue and waits for its ACK and FIN responses.
        """
        
        self._cmd_idx = 0
        
        cmd: str
        response: str
        while self.run.is_set():
            
            # Get the next command in the list if there is a next command
            with self.lock:
                if self._cmd_idx == len(self._cmd_list):
                    return
                cmd = self._cmd_list[self._cmd_idx]
            
            # Ensure the serial connection is writable and write command
            if not self.serial_conn.writable():
                print("Serial port is not writable, unable to send commands, terminating serial thread")
                return
            self.serial_conn.write(cmd.encode())
            print(f"Executing command: '{cmd}' ... ", end="", flush=True)
            
            # Wait for ACK
            while not self.serial_conn.in_waiting and self.run.is_set():
                if not self.run.is_set():
                    return
                sleep(0.1)
            response = self.serial_conn.readline().decode('utf-8').strip()
            if response != "ACK":
                print(f"Got {response} while waiting for ACK, terminating serial thread")
                return
            print("ACK ... ", end="", flush=True)

            # Wait for FIN
            while not self.serial_conn.in_waiting:
                if not self.run.is_set():
                    return
                sleep(0.1)
            response = self.serial_conn.readline().decode('utf-8').strip()
            if response != "FIN":
                print(f"Got {response} while waiting for FIN, terminating serial thread")
                return
            print("FIN")
            
            # Increment cmd index
            self._cmd_idx += 1

        
    def move(self, x: int, y: int, z: int) -> bool:
        if x < 0 or y < 0 or z < 0:
            return False
        if x > X_STEP_MAX or y > Y_STEP_MAX or z > Z_STEP_MAX:
            return False
        self.execute_cmds([f"CO {x} {y} {z}"])
        return True

    def home(self) -> None:
        self.execute_cmds(["HOME "])
