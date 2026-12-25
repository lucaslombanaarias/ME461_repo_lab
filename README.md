# ME 461 Labs, Fall 2026 (UIUC)

The seven labs from ME 461, Computer Control of Mechanical Systems, at the University of Illinois Urbana-Champaign. They start with soldering a circuit board and end with a two-wheeled robot that balances on its own.

All of the code is C running on a Texas Instruments TMS320F28379D LaunchPad, a small microcontroller board. It was written in Code Composer Studio (CCS).

Labs 2 to 6 were done by Lucas Lombana Arias and Simi Kama. Lab 7 was done by Lucas Lombana Arias, Simi Kama, Grace Carsello and Nick Karamanian.

## Where each lab is

Each lab is in `workspace/`. The code we wrote is in the main file. Everything else in the folder is Texas Instruments and course support code.

| Lab | What it is about | Folder | Main file |
|-----|------------------|--------|-----------|
| 1 | Soldering the board and running a first program | `workspace/lab1`, `workspace/printtest` | `lab1_main.c`, `printtest_main.c` |
| 2 | Turning LEDs on and reading push buttons | `workspace/lab2`, `workspace/lab2_copy` | `lab2_main.c`, `lab2_copy_main.c` |
| 3 | Dimming an LED, driving motors and playing a song | `workspace/lab3` | `lab3_main.c` |
| 4 | Measuring voltages and filtering out noise | `workspace/lab4` | `lab4_main.c` |
| 5 | Reading a motion sensor | `workspace/lab5` | `lab5_main.c` |
| 6 | A robot car that holds a speed, steers and follows a wall | `workspace/lab6` | `lab6_main.c` |
| 7 | A two-wheeled robot that balances | `workspace/lab7` | `lab7_main.c` |

In Lab 2, `lab2` is Exercise 1 and `lab2_copy` is Exercises 2 to 4.

## The labs

### Lab 1: Soldering and Introduction to the Hardware and Software

We soldered the parts onto the green breakout board, which holds the LEDs, buttons, buzzer and connectors and plugs into the microcontroller board. We used this board for the rest of the semester. After that we set up the software tools and ran two starter programs that blink LEDs and print text to the PC.

**Topics:** soldering, Git, CCS, building and loading a program, serial printing to Tera Term.

### Lab 2: Digital I/O

We wrote one function that lights the rows of LEDs and one that reads the four push buttons. A timer runs them at a fixed rate. In the second half the LEDs count up in binary, and the count pauses while two of the buttons are held down. This was also where we learned to stop the program with the debugger and look at its variables.

**Topics:** GPIO inputs and outputs, CPU timer interrupts, bit masks, breakpoints and the watch window.

### Lab 3: PWM (Pulse Width Modulation)

A microcontroller pin is either fully on or fully off. Switching it on and off thousands of times a second, and changing how long it stays on each time, gives control over everything in between. With that we dimmed an LED, drove the robot's two motors forward and backward, and set the angle of two hobby servo motors. The last exercise plays the Bad Piggies theme on the buzzer.

**Topics:** the EPWM peripheral, duty cycle, a 20 kHz carrier for the motors and 50 Hz for the servos, pin multiplexing, functions that turn a motor command or a servo angle into a duty cycle.

### Lab 4: ADC (Analog to Digital Converter)

The voltage from a joystick or a microphone changes smoothly, and the microcontroller can only measure it at fixed moments. We measured a signal 1000 times a second and sent it back out to compare the two on an oscilloscope. Signals that change faster than the measurements can follow come out wrong, and we showed that on the scope. Then we wrote digital filters, which are short pieces of math that remove unwanted parts of a signal. One smooths the joystick readings. Another only passes a 2000 Hz tone picked up by the microphone.

**Topics:** ADC and DAC, hardware interrupts triggered by the end of a conversion, sampling and aliasing, FIR low-pass and band-pass filters designed in MATLAB, timing an interrupt with a logic analyzer.

### Lab 5: SPI Serial Communication and the MPU-9250 IMU

SPI is a common way for chips to talk to each other over a few shared wires. We set the microcontroller up to talk to two chips. One is a small helper chip that takes two numbers from us and sends two measurements back. The other is a motion sensor that reports acceleration and rotation speed in three directions. We read the motion sensor 1000 times a second, looked at the signals on an oscilloscope, and adjusted the sensor so it reads zero when it is sitting still.

**Topics:** the SPI peripheral in master mode, FIFO receive interrupts, slave select, the DAN28027 chip, MPU-9250 register reads and writes, scaling raw readings to g and degrees per second, accelerometer offsets.

### Lab 6: DC Motor Speed Control and Steering a Three Wheel Robot Car

This lab is a three-wheeled robot car. Sensors on the motors report how far each wheel has turned. A feedback controller checks the wheel speeds 250 times a second and adjusts the motor power so each wheel holds the speed we ask for. To steer, the controller makes one wheel go faster than the other. We drove the car wirelessly from a Python program on a laptop, and the car works out its own position and heading from how far its wheels have turned. In the last exercise it uses two distance sensors to follow the wall on its right and turn left at corners.

**Topics:** the eQEP peripheral and optical encoders, wheel velocity from encoder angle, PI speed control with anti-windup, coupled PI control for steering, dead reckoning of position and heading, CAN distance sensors, right wall following with proportional control.

### Lab 7: Balance Control and Steering of the Segbot

The Segbot is a two-wheeled robot that stands upright like a Segway and falls over unless its wheels keep correcting. To balance, it has to know how far it is tilted. The motion sensor from Lab 5 gives two measurements of tilt. One reacts slowly and the other drifts over time, so a Kalman filter combines them into a single estimate. A balance controller uses that estimate to drive the wheels and keep the robot upright. We then added steering and driving forward and backward from a laptop.

<a href="https://www.youtube.com/watch?v=Vw0cQwGXFv0"><img src="workspace/lab7/media/segbot_preview.webp" alt="Sped-up preview: the Segbot balancing, turning and driving around the arena floor" width="300"></a>

**[Watch the Segbot on YouTube](https://www.youtube.com/watch?v=Vw0cQwGXFv0)**

**Topics:** sampling every sensor in order each millisecond, checking signal polarity, Kalman filter sensor fusion, full state feedback balance control, PID turn control, PI speed control, tuning gains by hand.

## Opening the code

1. Install CCS 20.5.1.
2. Clone the repo into `C:\lucas16_smridhi3`, because the projects have that path built in. Then in CCS use File → Open Folder and pick the `workspace` folder.
3. Pick a lab project, build it, and load it onto the LaunchPad over USB.

Labs 6 and 7 also have a `python/` folder with the laptop program used to drive the robot.

## What is not ours

Everything outside `workspace/` is course material: Texas Instruments libraries, datasheets, board design files and 3D part files. `workspace/HW2code` is the course starter code for Homework 2. The lab handouts and the starter projects were written by the ME 461 course staff.
