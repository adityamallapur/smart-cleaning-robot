
# ==========================================
# SMART CLEANING ROBOT - RASPBERRY PI 5
# GPIO numbering: BCM
# ==========================================

# WHEEL DRIVER - L298N DRIVER 1

# Right wheels - Channel A
RIGHT_EN = 13
RIGHT_IN1 = 16
RIGHT_IN2 = 20

# Left wheels - Channel B
LEFT_EN = 19
LEFT_IN1 = 5
LEFT_IN2 = 6

# BRUSH DRIVER - L298N DRIVER 2

BRUSH_EN = 18
BRUSH_IN1 = 21
BRUSH_IN2 = 26

# Default speeds (0-255)
DEFAULT_WHEEL_SPEED = 130
DEFAULT_BRUSH_SPEED = 180

# Robot dimensions (metres)
WHEEL_RADIUS = 0.035
TRACK_WIDTH = 0.30  # Provisional: measure wheel-centre distance

# Safety
COMMAND_TIMEOUT = 0.5
PWM_FREQUENCY = 1000

# Motion limits
MAX_LINEAR_SPEED = 0.30
MAX_PWM_DUTY = 0.70

# Minimum starting PWM for initial testing.
# Calibrate only after confirming electrical saf  
MIN_PWM_DUTY = 0.40

