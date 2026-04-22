Senior design fall 2025 code and schematics repository

This repository is split into 3 folders:
- raspberrypi: Code deployed to the raspberry pi. Mostly test code that is no longer used.
- microcontroller: Code deployed to the stm microcontroller. Everything in this folder is used on the STM.
- schematics: KiCad schematics of the electrical systems
- depthvision: This is a folder made specifically by one team member for his own testing. It includes some of the trained ML models and test scripts for translating coordinates from gantry to camera.
- interface: This is the working integrated module. Running 'python -m interface' on the top level (SD2025....) will call this entire folder as a module.
