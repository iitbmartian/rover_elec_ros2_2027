# arm_cmd: GUI / arm_cmd script -> odrive_can.  joint: shoulder | elbow | both
#
# Streamed (re-send at least every 0.5 s, otherwise odrive_can puts the joint back to idle):
#   free       axis IDLE, brake released
#   open_loop  lock-in spin, no encoder needed. value = lock-in vel [motor turn/s, sign = direction],
#              current [A], capped at 2 A
#   velocity   closed loop, value = joint deg/s (positive = clockwise)
#   position   closed loop, value = joint deg from the vertical zero
# One-shot:
#   idle       axis IDLE, brake engaged
#   kill       BOTH joints IDLE + brakes engaged, aborts calibration (joint is ignored)
#   zero       the current position is the vertical (0 deg)
#   calibrate  harmonic + encoder offset calibration, then save (ODrive reboots)
#   spi        value 1 = load encoder is the SPI AS5047P, 0 = onboard encoder (saves, ODrive reboots)
#   upload     text = config JSON (odrivetool backup-config format), saves, ODrive reboots
#   ramp       value = velocity ramp rate in joint deg/s^2 (always applied to both joints)
string joint
string cmd
float32 value
float32 current
string text
