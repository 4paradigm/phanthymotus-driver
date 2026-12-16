import json,struct,sys,unittest
from types import ModuleType
from pathlib import Path
from unittest.mock import Mock,patch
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
    def test_existing_matrix_output_remains_at_port_zero(self):
        card=Thermometry(None,"test",{"enabled":True},Mock())
        outputs=card.get_tool()["topic_out"]
        self.assertEqual(["/test/lynx_m20/thermometry/matrix",
                          "/test/lynx_m20/thermometry"],
                         [output["topic"] for output in outputs])
        self.assertEqual(["data/json","data/json"],
                         [output["format"] for output in outputs])

    def test_full_sensor_matrix_point_region_and_published_payload(self):
        from array import array
        import base64
        values=array("f",[25.0])*(640*512)
        if sys.byteorder!="little":
            values.byteswap()
        binary=values.tobytes()
        metadata={"channelID":2,"jpegPicWidth":640,"jpegPicHeight":512,"jpegPicLen":0,
                  "p2pDataLen":len(binary),"temperatureDataLength":4,"isFreezedata":False,"visiblePicLen":0}
        raw=(b"--full\r\nContent-Type: application/json\r\n\r\n"+
             json.dumps({"JpegPictureWithAppendData":metadata}).encode()+
             b"\r\n--full\r\nContent-Type: application/octet-stream\r\n\r\n"+binary+b"\r\n--full--\r\n")
        client=Mock()
        client.request_response.return_value=("multipart/mixed; boundary=full",raw)
        card=Thermometry(None,"test",{"enabled":True,"channel_id":2,"matrix_float32_c_verified":True},client)
        result=card.dispatch("region",{"x":0,"y":0,"width":640,"height":512})
        self.assertEqual(327680,result["valid_pixels"])
        self.assertEqual(25.,result["mean_c"])
        self.assertEqual(25.,card.dispatch("point",{"x":639,"y":511})["mean_c"])
        card.pub=Mock()
        with patch.dict(sys.modules,{"std_msgs.msg":type("Msg",(),{"String":type("String",(),{})})}):
            self.assertEqual("ready",card.dispatch("matrix",{})["state"])
        payload=json.loads(card.pub.publish.call_args.args[0].data)
        self.assertEqual(binary,base64.b64decode(payload["data"]))
        self.assertEqual("float32-le-base64",payload["encoding"])
        self.assertEqual("C",payload["unit"])

    def test_invalid_regions_do_not_acquire_device(self):
        client=Mock()
        card=Thermometry(None,"test",{"enabled":True,"channel_id":2,"matrix_float32_c_verified":True},client)
        for args in ({"x":True,"y":0},{"x":640,"y":0},{"x":-1,"y":0}):
            self.assertEqual("error",card.dispatch("point",args)["state"])
        client.request_response.assert_not_called()

    def test_dimensions_must_match_verified_sensor_and_nonfinite_is_not_zero(self):
        client=Mock()
        client.request_response.return_value=("multipart/mixed; boundary=b",fixture())
        card=Thermometry(None,"test",{"enabled":True,"channel_id":2,"matrix_float32_c_verified":True},client)
        self.assertEqual("error",card.dispatch("point",{"x":0,"y":0})["state"])
        matrix={"width":2,"height":2,"binary":struct.pack("<4f",float("nan"),float("inf"),-2,4)}
        self.assertEqual(2,measure(matrix,0,0,2,2)["valid_pixels"])
        self.assertEqual(1,measure(matrix,0,0,2,2)["mean_c"])
        self.assertIsNone(measure(matrix,0,0,2,1)["mean_c"])

    def test_matrix_publisher_prepared_before_bridge_start(self):
        std=ModuleType("std_msgs")
        msg=ModuleType("std_msgs.msg")
        msg.String=type("String",(),{})
        std.msg=msg
        nodes=Mock()
        nodes.core_bridge=None
        card=Thermometry(nodes,"test",{"enabled":True})
        with patch.dict(sys.modules,{"std_msgs":std,"std_msgs.msg":msg}):
            card.prepare_core()
            card.prepare_core()
        self.assertEqual(2,nodes.core.create_publisher.call_count)
        nodes.core.create_publisher.assert_any_call(msg.String,"/test/lynx_m20/thermometry/matrix",1)
        nodes.core.create_publisher.assert_any_call(msg.String,"/test/lynx_m20/thermometry",1)
    def test_real_device_descriptor_and_jpeg_media_type(self):
        raw=fixture(channelID=2,channel=None,visiblePicLen=0)
        raw=raw.replace(b'"channel": null, ',b'').replace(b'image/jpeg',b'image/pjpeg')
        matrix=decode_matrix("multipart/form-data; boundary=b",raw,2)
        self.assertEqual((2,2),(matrix["width"],matrix["height"]))
    def test_device_jpeg_checksum_trailer(self):
        raw=fixture(channelID=2,channel=None,jpegPicLen=6)
        raw=raw.replace(b'"channel": null, ',b'').replace(b'image/jpeg',b'image/pjpeg')
        raw=raw.replace(b'\xff\xd8\xff\xd9',b'\xff\xd8\xff\xd9\x9c\x52')
        self.assertEqual(2,decode_matrix("multipart/form-data; boundary=b",raw,2)["width"])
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
        p=Thermometry(None,"test",{"enabled":True,"channel_id":2,"matrix_float32_c_verified":True,
                                "matrix_width":2,"matrix_height":2},c)
        self.assertEqual(20,p.dispatch("point",{"x":1,"y":0})["mean_c"])
        self.assertEqual("GET",c.request_response.call_args.kwargs.get("method","GET"))
