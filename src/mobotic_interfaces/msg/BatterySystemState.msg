# Aggregate readiness of all configured battery participants.

std_msgs/Header header

bool communication_ok
bool system_ready
bool high_voltage_connected
float32 minimum_percentage
# Minimum SOC rounded to a whole percent (0..100). -1 means unavailable.
int8 minimum_percent -1
string[] stale_batteries
string[] faulted_batteries
string status_message
