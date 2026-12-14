std_msgs/Header header

# Current gear enumeration
Gear gear

# Gear command enumeration
Gear cmd

# Gear command enumeration
Gear driver

# Gear reject enumeration
GearReject reject

# Gear number selection (when in manual)
GearManual gear_manual

# Gear number command (when in manual)
GearManual cmd_manual

# Statuses
bool reject_new
bool power_latched
bool shift_in_progress
bool external_control

# Faults
bool ready # Ready to execute commands
bool override_active  # Active override
bool override_other # Override from other system
bool fault # Fault of any kind
bool bad_crc # CRC error on most recent command

##### Start of slower secondary report #####

# Degradation of any kind
bool degraded

# USB connected
bool usb_connected

# Actuator temperature
float32 actuator_temp # degC

# Feature support
bool support_cmd_manual

# All conditions required for calibration satisfied
bool ready_to_calibrate

# Request brake apply/release
bool req_brake_cal     # Apply for gear shift calibration
bool req_brake_release # Zero for a second to cycle BTSI

# Command source
CmdSrc cmd_src

# Diagnostics omitted to ruduce message size and clutter
# See GearDiagnostics.msg
