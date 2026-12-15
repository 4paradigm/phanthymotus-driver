from hikvision_camera import Camera
def build(nodes,namespace,cfg):
    return Camera(nodes,namespace,"inspection_camera",cfg)
