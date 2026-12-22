std_msgs/Header header

uint64 software_version # 软件版本
uint64 hardware_version # 硬件版本

# 以下是旧的PowerBatteryStatus.msg定义
int32 battery_installed  # 0x00都不存在，0x01小电池存在，0x02大电池存在，0x03大小电池都存在
int32 battery_working    # 0x01大电池，0x10小电池

float32 master_battery_voltage # 电池电压信息
float32 master_battery_current # 电池电流信息
float32 master_battery_power   # 电池电量

int16 master_battery_sampled_voltage
int16 master_battery_sampled_current
uint16 master_battery_soh
uint16 master_battery_sop
int16 master_battery_temperature1
int16 master_battery_temperature2
uint32 master_battery_warn
uint32 master_battery_version
uint32 master_battery_reserve


float32 little_battery_voltage # 小电池电压信息
float32 little_battery_current # 小电池电流信息
float32 little_battery_power   # 小电池电量

int8 pg12a # 00低，01高
int8 pg12b # 00低，01高
int8 pg12c # 00低，01高
int8 pg12d # 00低，01高
int8 pg5cd # 00低，01高
int8 pg5ab # 00低，01高

int8 pgrdc2    # 00低，01高
int8 pgrdc1    # 00低，01高
int8 pgheader  # 00低，01高
int8 pgbutton2 # 00低，01高

# 以下是omni电源板新增的引脚状态
int8 estop_sta # 00低，01高 (omni-87 实测未拍急停/正常上电态为 0，配合 is_estop/is_remote_estop 判定)
int8 pg_12a_in # 00低，01高
int8 pg_24v_in_a # 00低，01高
int8 pg_24v_in_b # 00低，01高
int8 switch_wst # 00低，01高
int8 switch_12va # 00低，01高
int8 switch_24va # 00低，01高
int8 switch_24vb # 00低，01高
int8 en_5v_a # 00低，01高
int8 power_stop # 00低，01高
int8 bat_stop # 00低，01高
int8 switch_wst2 # 00低，01高


# 以下是旧的PowerBoardKeyStatus.msg定义
# power board status
uint32 work_time
std_msgs/Bool is_estop
std_msgs/Bool is_remote_estop
std_msgs/Bool is_power_on

# 以下是旧的PowerStatus.msg定义
# temperature information
float32 waist_temp # 腰部MOS温度
float32 arm_a_temp # 臂A MOS温度
float32 arm_b_temp # 臂B MOS温度
float32 leg_a_temp # 腿A MOS温度
float32 leg_b_temp # 腿B MOS温度

float32 waist_temp_max # 腰部MOS温度最大值
float32 arm_a_temp_max # 臂A MOS温度最大值
float32 arm_b_temp_max # 臂B MOS温度最大值
float32 leg_a_temp_max # 腿A MOS温度最大值
float32 leg_b_temp_max # 腿B MOS温度最大值

float32 waist_temp_min # 腰部MOS温度最小值
float32 arm_a_temp_min # 臂A MOS温度最小值
float32 arm_b_temp_min # 臂B MOS温度最小值
float32 leg_a_temp_min # 腿A MOS温度最小值
float32 leg_b_temp_min # 腿B MOS温度最小值

# current information
float32 arm_a_curr # 臂A电流
float32 arm_b_curr # 臂B电流
float32 leg_a_curr # 腿A电流
float32 leg_b_curr # 腿B电流
float32 waist_curr # 腰部电流
float32 head_curr  # 头部电流

float32 arm_a_curr_max # 臂A电流最大值
float32 arm_b_curr_max # 臂B电流最大值
float32 leg_a_curr_max # 腿A电流最大值
float32 leg_b_curr_max # 腿B电流最大值
float32 waist_curr_max # 腰部电流最大值
float32 head_curr_max  # 头部电流最大值

float32 arm_a_curr_min # 臂A电流最小值
float32 arm_b_curr_min # 臂B电流最小值
float32 leg_a_curr_min # 腿A电流最小值
float32 leg_b_curr_min # 腿B电流最小值
float32 waist_curr_min # 腰部电流最小值
float32 head_curr_min  # 头部电流最小值

float32 arm_a_volt #臂A电压
float32 arm_b_volt #臂B电压
float32 leg_a_volt #腿A电压
float32 leg_b_volt #腿B电压
float32 waist_volt #腰部电压
float32 bus_volt   #母线电压

float32 arm_a_volt_max #臂A电压最大值
float32 arm_b_volt_max #臂B电压最大值
float32 leg_a_volt_max #腿A电压最大值
float32 leg_b_volt_max #腿B电压最大值
float32 waist_volt_max #腰部电压最大值
float32 bus_volt_max #母线电压最大值

float32 arm_a_volt_min #臂A电压最小值
float32 arm_b_volt_min #臂B电压最小值
float32 leg_a_volt_min #腿A电压最小值
float32 leg_b_volt_min #腿B电压最小值
float32 waist_volt_min #腰部电压最小值
float32 bus_volt_min #母线电压最小值

float32 bus_current #母线电流
float32 a_volt_24v #24V A电压
float32 a_current_24v #24V A电流
float32 b_volt_24v #24V B电压
float32 b_current_24v #24V B电流
float32 volt_12v #12V 电压
float32 current_12v #12V 电流
float32 volt_5v #5V 电压
float32 current_5v #5V 电流