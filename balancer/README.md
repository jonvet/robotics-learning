# Self-balancing robot

For this exercise I built a self-balancing 2-wheel robot in 3 ways.
- Attempt 1: using the [SIK's](https://uk.robotshop.com/products/sparkfun-inventors-kit-v412) black base plate as chassis. This worked reasonably well
- Attempt 2: with a 3D printed [double deck](./chassis/balancer_1/) chassis. This one struggled to balance. I think the main reason was the weight of the chassis
- Attempt 3: with a 3D printed [verticle cradle](./chassis/balancer_2/) chassis. This one was more light weight and also worked fine - though it was a bit less stable than attempt 1. 

| Photo | Video |
| --- | --- |
| <img src="../assets/balancer.webp" alt="Robot with the SIK base plate" width="240"><br>Attempt 1 | https://github.com/user-attachments/assets/19cc0e2d-6eaa-414b-bcba-ebba00b8aae7 |
| <img src="../assets/balancer2.webp" alt="Robot with the vertical cradle" width="240"><br>Attempt 3 | https://github.com/user-attachments/assets/6fbd5537-b03c-4606-8f52-24726c8aff6b |

## Hardware

In the first attempt I relied almost fully on equipment I had anyway from the SIK. The only additional piece of equipment I bought was a Gyroscope Accelerometer module. I bought a MPU-6050 from Amazon.

For attempt 2, I 3D-printed my own [chassis](/chassis/README.md), because using the base plate from the inventor's kit was turned out to be difficult to balance.

## Wiring

[![Balancer wiring diagram](wiring.svg)](wiring.svg)

[Open the editable Fritzing project](wiring.fzz) to see the breadboard and the schematic.

| Part | RedBoard connections |
| --- | --- |
| GY-521 (MPU-6050) | D2 → SDA, D3 → SCL |
| Left motor (A) | D5 → PWMA, D7 → AIN1, D8 → AIN2 |
| Right motor (B) | D6 → PWMB, D9 → BIN1, D10 → BIN2 |
| Slide switch | D4 and STBY share the centre terminal. The outer terminals connect to 5 V (ON) and GND (OFF). |

A 10 kΩ resistor connects the centre terminal to GND. The four-AA pack plugs into the RedBoard barrel jack. VIN supplies the motor driver’s VM pin. Both modules use the 5 V and GND rails.

The diagram shows one possible wire layout. Lift the wheels. In test mode, use `L` and `R` to check that each wheel turns forward.

Diagram adapted from [SparkFun Circuit 5B](https://github.com/sparkfun/Fritzing_Parts/blob/main/kits/15267_21301_sfe_inventors_kit_with_redboard_qwiic_v41/SIK_Circuit_5B_Remote-Controlled_Robot.fzz) with [Fritzing](https://fritzing.org/) and [KingDarBoja’s GY-521 part](https://github.com/fritzing/fritzing-parts/blob/master/core/InvenSense_MPU6050.fzp). [CC BY-SA 3.0](https://creativecommons.org/licenses/by-sa/3.0/).

## Code

The code in [balancer.ino](balancer.ino) should be mostly self-explanatory, but here a few notes:

There is a calibration sequence one has to go through initially:
- `G`: calibrate the gyroscope: measure the gyro's rotation rate when the robot is still, so we can subtract that error from any readings
- `U`: keep the robot level, to teach it what "balanced" neans
- `F`: lean forward, to teach it where forward is
- `T`: enter test mode
- `L`: test left wheel
- `R`: test right wheel
- `W`: test both wheels
- `WW` runs both wheels for 10 seconds, better for debugging (e.g. gives more time for measuring voltage) 
- `V`: confirm wheels are turning in the right directions
- `B`: enter balance mode
- `S`: save everything to EEPROM
- the 2 meter readings (accelerometer and gyroscope) are combined using a simple filter
- The accelerometer estimates tilt relative to the calibrated upright position.
- Subtract the gyro offset measured while the robot was still (`G`) from the current gyro rate. Multiply the result by the time between samples and add it to the previous angle estimate.
- The filter moves this prediction toward the accelerometer angle by `dt / (0.5 s + dt)` of the difference. Here `dt` is the time between samples, and `0.5 s` is the time constant that sets how quickly the filter applies the correction.

Whether the bot will balance will depend on many things.. the weight of the chassis, weight distribution, what surface it's placed on etc. Attempt 1 worked with the default parameters, attempt 3 required some tuning. These are the parameters you can tweak after calibration:
- `p`: Proportional gain - how much PWM per degree of tilt
- `d`: Derivative gain - is the tilt accelerating or not? Helps to dampen the movement
- `t`: adjust the target angle, e.g. send t3.0 to adjust by 3 degrees. Not needed if `U` was set correctly
- `m`: Minimum PWM offset - minimum PWM to overcome friction, depends a lot on which surface you put the robot on
- `o`: Maximum PWM - o255 is 100%, o128 is ~ 50%

## Learnings

## Setup
Install SoftwareWire version 1.6.0 through the Arduino Library Manager.