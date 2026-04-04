# GUI command message for controlling the perception system
std_msgs/Header header

# Command type: set_mode, refresh, reset, etc.
string command

# Command data (JSON string or key-value pairs)
string data
