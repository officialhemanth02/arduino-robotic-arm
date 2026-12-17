# GitHub & LinkedIn Copy — Project 3: 5-DOF Arduino Robotic Arm (Human-Written)

## GitHub "About" Description
```text
5-DOF Arduino robotic arm driven over I2C with a PCA9685 PWM board. Includes smooth non-blocking motion, per-joint angle limits, safe boot calibration, EEPROM record-and-playback, and a Serial command API with a Python CLI.
```
Suggested topics: `arduino` `robotics` `robotic-arm` `pca9685` `servo-control` `embedded-systems` `eeprom` `cpp` `python` `automation`

## LinkedIn Post
```text
Wrapped up the third project in my Arduino robotics series: a 5-DOF robotic arm (base, shoulder, elbow, wrist, gripper) driven through a PCA9685 I2C PWM driver.

A few practical lessons went into this build:
- Powering MG996R servos off an Arduino 5V pin never ends well, so the arm runs on an external 5V-6V regulated supply with a shared common ground and a 1000 uF cap.
- Servos can bind or snap on boot, so I wrote a separate first-power-up calibration sketch to center every joint before attaching the horns, plus per-joint software angle limits in the main firmware.
- Instead of jumping straight to target angles, the firmware interpolates smoothly using millis(), supports saving up to 24 waypoints in EEPROM for looping playback, and accepts live Serial commands from a Python CLI.

Demo video: [Link]
Code, power budget, wiring tables & calibration guide: [Link]

That wraps up the three-project series (4WD autonomous rover, 4WD gesture-controlled rover, and 5-DOF robotic arm). Always happy to chat about embedded systems or robotics projects.

#Arduino #Robotics #EmbeddedSystems #Automation #Engineering
```

## LinkedIn "Projects" Section
```text
Built a 5-DOF robotic arm (base, shoulder, elbow, wrist, gripper) in C++ using an Arduino Uno, PCA9685 16-channel I2C PWM driver, and MG996R/SG90 servos powered by an isolated 5V-6V regulated rail. Implemented non-blocking motion interpolation, per-joint collision limits, a safe first-boot calibration routine, EEPROM-backed record-and-playback sequencing (up to 24 poses), and a Serial command parser paired with a Python CLI controller.
```
