from hikvision_camera import Camera
def build(nodes,namespace,cfg):
    return Camera(nodes,namespace,"thermal_camera",cfg)
