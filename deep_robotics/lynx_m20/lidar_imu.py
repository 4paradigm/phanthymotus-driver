from optional_stream import StreamCard, imu_sample
def convert(msg): return imu_sample(msg),None
def build(nodes,namespace,config):
    from sensor_msgs.msg import Imu
    return StreamCard(nodes,namespace,"lidar_imu","Two LiDAR IMU sources 201/202; physical placement unverified",config,
        [("201","/LIDAR/IMU201",Imu,convert),("202","/LIDAR/IMU202",Imu,convert)])
