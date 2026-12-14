# arm_status: odrive_can -> GUI, 10 Hz. Index 0 = shoulder, 1 = elbow.
string[2] mode
bool[2] alive
string[2] odrive          # axis state, errors, procedure result
float32[2] pos_turns      # ODrive pos_estimate: motor turns, or joint turns with the SPI encoder
float32[2] angle_deg      # from the vertical zero, NaN if not zeroed
float32[2] vel_deg_s
bool[2] spi
bool[2] brake_engaged
bool[2] brake_connected
float32 ramp_deg_s2
string message            # last event / error
