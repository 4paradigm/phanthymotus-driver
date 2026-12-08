from optional_stream import StreamCard, finite
def convert(msg):
    if not 0<len(msg.data)<=256: raise ValueError("unexpected item count")
    return {"item_count":len(msg.data),"items_raw":[finite(x) for x in msg.data],"unit":None},None
def build(nodes,namespace,config):
    from std_msgs.msg import Float64MultiArray
    return StreamCard(nodes,namespace,"weight_sensor","Optional raw weight items; units and physical sensor unverified",config,
        [("weight","/WEIGHT_ITEMS",Float64MultiArray,convert)])
