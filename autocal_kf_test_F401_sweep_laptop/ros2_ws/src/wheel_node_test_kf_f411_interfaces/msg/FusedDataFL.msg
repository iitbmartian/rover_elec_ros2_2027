# The FL wheel's onboard EKF estimate - new, additive telemetry sent by
# wheel_node_test's STM32 firmware (stm32_fl_kf_test, FUSED_DATA CAN
# frame) at FUSED_TX_PERIOD_MS (default 20Hz), independent of the old
# 2Hz MOTOR_DATA/SENSOR_DATA frames can_interfaces/EncoderDataFL.msg
# already carries (those are unchanged - this is a SEPARATE message for
# a SEPARATE, new CAN frame, not a replacement).
#
# Published by this package's fused_data_can_bridge node, which is the
# only thing in this test that touches a raw CAN socket directly -
# wheel_test_node.py (the control node) only ever sees ROS topics/params,
# same separation of concerns as the real rover_mobility (mobility_node.py
# never touches CAN directly either).

int32 fused_theta_fl   # fused steering angle estimate, raw AS5600 12-bit units [0,4096)
int32 fused_omega_fl   # fused steering angular rate estimate, raw AS5600 units/sec

# Quality byte, decoded - see stm32_fl_kf_test's CAN_Send_FusedData()
bool as_ok_fl    # AS5600 responded ok at the time this estimate was last updated by a mag reading
bool bno_ok_fl   # BNO055 is up and in NDOF fusion mode

# NEW (2026-12-05, wheel_node_test_kf): the RAW (pre-fusion) gyro
# reading, same units as fused_omega_fl - telemetered alongside the
# fused estimate specifically so this KF-only test rig can show
# "raw sensor vs KF estimate" side by side, at the same ~20Hz cadence.
# Independent of ekf_gyro_trust - sent even when gyro fusion is
# disabled (it's diagnostic telemetry, not a filter input).
int32 raw_gyro_fl
