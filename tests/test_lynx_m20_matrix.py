import json,struct,sys,unittest
from pathlib import Path
from unittest.mock import Mock
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from thermometry import decode_matrix,measure, Thermometry
def fixture(**changes):
    m={"channel":2,"jpegPicWidth":2,"jpegPicHeight":2,"jpegPicLen":4,"p2pDataLen":16,"temperatureDataLength":4,"isFreezedata":False,"visiblePicLen":0}
    m.update(changes)
    def part(ct,raw):
        return b"--b\r\nContent-Type: "+ct+b"\r\n\r\n"+raw+b"\r\n"
    return (part(b"application/json",json.dumps({"JpegPictureWithAppendData":m}).encode())+
            part(b"image/jpeg",b"\xff\xd8\xff\xd9")+part(b"application/octet-stream",struct.pack("<4f",10,20,30,40))+b"--b--\r\n")
class MatrixTests(unittest.TestCase):
    def test_point_and_region(self):
        m=decode_matrix("multipart/mixed; boundary=b",fixture(),2)
        self.assertEqual(40,measure(m,1,1,1,1)["mean_c"])
        self.assertEqual({"min_c":10.,"max_c":40.,"mean_c":25.,"valid_pixels":4,"total_pixels":4},measure(m,0,0,2,2))
    def test_reject_wrong_encoding_dimensions_or_frozen(self):
        for changes in ({"temperatureDataLength":2},{"isFreezedata":True},{"p2pDataLen":12},{"channel":1},{"jpegPicWidth":100000}):
            with self.assertRaises(ValueError):decode_matrix("multipart/mixed; boundary=b",fixture(**changes),2)
    def test_requires_confirmed_unit_and_layout(self):
        c=Mock();p=Thermometry(None,"test",{"enabled":True,"channel_id":2},c)
        self.assertEqual("error",p.dispatch("point",{"x":0,"y":0})["state"])
        c.request_response.assert_not_called()
    def test_read_only_point(self):
        c=Mock();c.request_response.return_value=("multipart/mixed; boundary=b",fixture())
        p=Thermometry(None,"test",{"enabled":True,"channel_id":2,"matrix_float32_c_verified":True},c)
        self.assertEqual(20,p.dispatch("point",{"x":1,"y":0})["mean_c"])
        self.assertEqual("GET",c.request_response.call_args.kwargs.get("method","GET"))
