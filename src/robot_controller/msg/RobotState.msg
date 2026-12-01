# State of the robot as seen by its robot controller node.
uint8 OPERATIONAL=0       # the robot accepts motion commands
uint8 CONNECTION_LOSS=1   # no connection to the robot (or its driver is not running)
uint8 STOPPED=2           # stopped by the robot (protective/safeguard/emergency stop, powered off, program not running)
uint8 ERROR=3             # robot fault, safety violation or unknown condition

uint8                   state        # one of the constants above
string                  description  # human-readable detail, e.g. "safety_mode=PROTECTIVE_STOP"; empty if OPERATIONAL
builtin_interfaces/Time stamp        # time of publication
