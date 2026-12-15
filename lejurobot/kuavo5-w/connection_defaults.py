"""Operator-requested defaults for the commissioned Kuavo 5-W/Jaten topology.

These are replaceable factory/site defaults, not credentials for every Kuavo
software revision. Private overrides are stored separately in /config.
"""
DEFAULTS = {
    # SSH address is the reachable LAN address; ROS IP stays on the robot's
    # internal 192.168.26.x bus (verified live), otherwise rosbridge nodes
    # advertise on the WiFi subnet and the controller cannot reach them.
    'host': {'address': '10.100.129.216', 'user': 'leju_kuavo', 'ros_ip': '192.168.26.12'},
    'controller': {'address': '192.168.26.1', 'user': 'lab', 'ros_ip': '192.168.26.1'},
    'chassis': {'address': '192.168.26.22', 'user': 'jt', 'ros_ip': '192.168.26.22'},
}
DEFAULT_PASSWORDS = {'host': 'leju_kuavo', 'controller': '   ', 'chassis': 'lab123'}
