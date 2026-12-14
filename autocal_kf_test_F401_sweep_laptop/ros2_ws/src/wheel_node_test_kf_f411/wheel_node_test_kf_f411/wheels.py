"""
The hardcoded magnetic-encoder zero of each wheel: the raw AS5600 reading (0-4095)
when that wheel is at its zero position. Every calibration command takes --wheel
and sends that wheel's value to the STM32 (TUNE_EKF index 10), which stores it.

Edit here if a magnet or sensor is remounted (zero_calibrate prints the new value).
"""
MAG_ZERO_RAW = {
    'FL': 3466,
    'FR': 811,
    'BR': 2148,
    'BL': 989,
}
TUNE_INDEX_MAG_ZERO = 10  # TUNE_EKF index, see ekf_tune() in mobility_peripherals.c
