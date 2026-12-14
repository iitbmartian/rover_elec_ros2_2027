# NEW (wheel_node_test_kf_F411): diagnostic-only telemetry for the
# gyro+accelerometer complementary filter added in this F411 port - see
# stm32_fl_kf_test_kf_F411's IMU_DIAG CAN frame / CAN_Send_ImuDiag() /
# fuse_gyro_accel_rate(). None of these fields feed back into the EKF
# themselves (fused_rate_fl IS what feeds ekf_update_gyro(), but this
# message is a read-only COPY of that value for plotting, not the path
# that actually delivers it to the filter).

int32 raw_gyro_selected_fl   # raw (unfused) reading of whichever axis gyro_axis_select currently picks
int32 accel_axis_a_fl        # one of the 2 accelerometer axes perpendicular to the selected gyro axis
int32 accel_axis_b_fl        # the other accelerometer axis used for the tilt-rate computation
int32 fused_rate_fl          # gyro+accel complementary-filtered rate - what actually feeds ekf_update_gyro()
