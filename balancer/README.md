# Self-balancing robot

For this exercise I build a self-balancing 2-wheel robot.

## Hardware

In the first attempt I relied almost fully on equipment I had anyway from the [SparkFun Inventor's Kit](https://uk.robotshop.com/products/sparkfun-inventors-kit-v412). The only additional piece of equipment I bought was a Gyroscope Accelerometer module. I bought a MPU-6050 from Amazon.

For attempt 2, I 3D-printed my own [chassis](/chassis/README.md), because using the base plate from the inventor's kit was turned out to be difficult to balance.

## Code

The code in [balancer.ino](balancer.ino) should be mostly self-explanatory, but here a few notes:

- there is a calibration sequence one has to go through initially:
    - G: calibrate the gyroscope: measure the gyro's rotation rate when the robot is still, so we can subtract that error from any readings
    - U: keep the robot level, to teach it what "balanced" neans
    - F: lean forward, to teach it where forward is
    - T: enter test mode
    - L: test left wheel
    - R: test right wheel
    - W: test both wheels
    - WW runs both wheels for 10 seconds, better for debugging (e.g. gives more time for measuring voltage) 
    - V: confirm wheels are turning in the right directions
    - B: enter balance mode
    - S: save everything to EEPROM
- the 2 meter readings (accelerometer and gyroscope) are combined using a simple filter
    - The accelerometer estimates tilt relative to the calibrated upright position.
    - Subtract the gyro offset measured while the robot was still (`G`) from the current gyro rate. Multiply the result by the time between samples and add it to the previous angle estimate.
    - The filter moves this prediction toward the accelerometer angle by `dt / (0.5 s + dt)` of the difference. Here `dt` is the time between samples, and `0.5 s` is the time constant that sets how quickly the filter applies the correction. At the usual 10 ms interval, the filter closes 1.96% of the gap per update.

## Learnings
