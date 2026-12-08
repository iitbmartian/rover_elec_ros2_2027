# Published by arm_brakes (topic: arm_brake_state). brake1 = shoulder, brake2 = elbow.
# connected = arm_brakes currently has a working odrive-package connection to that ODrive.
# engaged   = last brake level actually written to the ODrive GPIO (only meaningful when connected).
bool brake1_connected
bool brake1_engaged
bool brake2_connected
bool brake2_engaged
