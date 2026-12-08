# Published by odrive_can (topic: arm_bldc_status). Index 1 = shoulder, 2 = elbow.
# ready = heartbeat fresh, axis in CLOSED_LOOP_CONTROL, no active errors, and odrive_can accepting commands.
# pos/vel are converted to JOINT units (rad, rad/s) with odrive_can's gear_ratios/directions/zero_offsets.
bool ready1
bool ready2
bool alive1             # heartbeat received recently
bool alive2
uint8 axis_state1
uint8 axis_state2
uint32 axis_error1
uint32 axis_error2
uint8 procedure_result1
uint8 procedure_result2
float32 pos1
float32 pos2
float32 vel1
float32 vel2
