std_msgs/Header header

# Match enumeration
uint8 MATCH_UNKNOWN=0
uint8 MATCH_MATCH=1
uint8 MATCH_MISMATCH=2

# Info
string name          # OEM_PLATFORM_MODULE
string app_version   # x.y.z
string boot_version  # x.y
string hw_rev
string app_signature # XXXXXXXX
string mac_addr      # XX:XX:XX:XX:XX:XX

# Config
string config_hash  # XXXXXXXX
uint8 config_count_modified
uint8 config_count_configured
bool config_nvm_blank
bool config_nvm_write_pending

# Monitor Crosscheck
uint8 match_monitor_fw
uint8 match_monitor_cfg

# License
string build_date   # YYYY/MM/DD
string license_date # YYYY/MM/DD
bool control_licensed

# Logging
string log_filename # XXXXXX.dbw
bool log_filesystem_present
bool log_fault

# Date/time
builtin_interfaces/Time datetime

# Temperature
float32 ecu_temp   # degC
float32 board_temp # degC
