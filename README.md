# Senior design fall 2025 code and schematics repository

This repository is split into 4 folders:
- microcontroller: Code deployed to the stm microcontroller. Everything in this folder is used on the STM.
- interface: This is the working integrated module. Running 'python -m interface' on the top level (SD2025....) will call this entire folder as a module.
- depthvision: This is a folder made specifically by one team member for his own testing. It includes some of the trained ML models and test scripts for translating coordinates from gantry to camera.
- schematics: KiCad schematics of the electrical systems

## Interface

This folder contains the interface module and provides a text interface and commands to access various gantry functions. The module should be run with `python -m interface` from the root directory of this repository.

Current commands:
- `home`: Begins the homing sequence.
- `ls`: Lists all currently detected tomatoes in various relevant coordinate frames.
- `pick <tomato id>`: Moves the arm to the position of the specified tomato.
- `pick all`: Moves the arm to each identified tomato in a sequence.
- `move <x> <y> <z>`: Tells the gantry to move to the requested xyz coordinates in stepper motor STEPS.
- `moveo`: Moves to the origin 0 0 0.
- `exit`: Exits the program.

Program execution begins in `interface/__main__.py`, and from there several threads are spawned with python context managers to handle various tasks. There is a thread for:

- Serial communication: Sends and waits for responses to and from the STM without blocking other program executions.
- Interface: Updates the camera livestream, process user inputs, and run the interface state machine.
- Keyboard Inputs: Blocks on an `input()` call to get user user input without blocking other program executions.
- Model Inferences: The model runs on a separate thread because it can take a significant amount of time to perform a single inference and would slow down whatever other thread it is placed on.

For these threads and relevant gantry functions, look in the appropriate `th_*.py` file. One of the most important functions for the user interface specifically is `controller_loop()` in `th_interface.py`. This is the loop that runs the state machine and actually executes commands. **To being understanding how the program works, START HERE.** Function and classes are well documented and code is separated into files based on functionality.

## Python Environment Management

The python environment is managed by Poetry. The Jetson is set to automatically activate the environment on start up. The startup message provides instructions on how to disable this behavior. Poetry is basically a wrapper for pip, so instead of running `pip install <library>` simply run `poetry add <library>` instead. Poetry will handel dependency and version solving for you.

## Branch Differences from main
- interface:
- depthvision:
- accel2: Only differs in STM code. Implemented accel/decel for multiple axes at the same time whereas main can only accel/decel the first/last motor to start/stop movement since they all run on the same timer. For more details visit user guide STM software section.

## Note
We weren't properly merging at the beginning of the project. As a result, there are many extraneous branches we have deleted. If these need to be explored for any reason they are saved as git tags. Instructions for restoring them from a tag to a branch using git commands can be found online.
