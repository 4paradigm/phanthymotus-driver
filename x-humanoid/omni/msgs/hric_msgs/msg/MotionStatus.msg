#运控错误码
uint32 NONE=0 # 无异常
uint32 UNKNOWN=400

std_msgs/Header header #时间戳和坐标系
geometry_msgs/Twist velocity #机器人腰部坐标系速度
uint8 walk_mode #行走状态 0: stop , 1: zero, 2: Z2S, 3: stand, 4: S2W, 5: walk, 6: start, 7: run, 8:STC, 9:CTS, 10:KCRAWL, 11:MCRAWL
# NOTE (verified on omni-87 via libcommunication.so CommunicationNav::publishMotionStatus @ 0x13a520
# and live E+F+A toggle 20:07:22.206->20:07:22.209): vendor firmware sets
# `is_console_control = (device_type == CtrlDeviceType::NAV_CTRL (5))`, i.e. the ACTUAL runtime
# polarity is INVERTED from the original vendor comment below:
#   True  = AUTO / NAV_CTRL (host console / Agent control)
#   False = MANUAL / REMOTE_CTRL (handheld RC control)
bool is_console_control #是否为遥控器操控 true:遥控器操纵false：导航操控 (实机极性相反，见上方 NOTE)
bool is_swing_arm #是否为walk摆臂状态
uint32 error_code #错误码