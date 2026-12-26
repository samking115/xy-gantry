# xy-gantry
Arduino code for a vertical XY gantry I designed and built for the Naval Air Systems Command Quantum Research and Applications Branch. Two stepper motors shake a quantum key distribution transmitter inside set parameters for stress testing.

The shaking was violent enough to make the motors skip steps. Steppers have no position feedback, so the code kept counting while the payload drifted off center. I added limit switches so the gantry can home itself. I worked with Claude Code to debug and to understand stepper timing.
