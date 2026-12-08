import sys, unittest
from pathlib import Path
from unittest.mock import patch
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from microphone import MicrophonePlugin
from audio_common import FORMAT, MESSAGE_TYPE, command, FRAME_BYTES
class Tests(unittest.TestCase):
    def card(self,cfg):
        return MicrophonePlugin(None,'test',cfg)
    def test_contract(self):
        card=self.card({})
        definition=card.get_tool()
        self.assertEqual("microphone",definition["name"])
        self.assertEqual(FORMAT,definition["topic_out"][0]["format"])
        self.assertEqual(MESSAGE_TYPE,definition["topic_out"][0]["message_type"])
        self.assertEqual("idle",card.dispatch("info",{})["state"])
    def test_disabled_and_boot_no_process(self):
        card=self.card({})
        with patch("microphone.subprocess.Popen") as spawn:
            card.start()
            self.assertEqual("error",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            spawn.assert_not_called()
        self.assertEqual("idle",card.dispatch("stop",{})["state"])
    def test_explicit_device(self):
        self.assertEqual(["arecord","-q","-D","plughw:CARD=USB,DEV=0","-t","raw","-f","S16_LE","-r","16000","-c","1"],command("arecord","plughw:CARD=USB,DEV=0"))
        for value in [None,"","bad; command","/tmp/device"]:
            with self.assertRaises(ValueError): command("arecord",value)
        self.assertEqual(640,FRAME_BYTES)
    def test_missing_device(self):
        card=self.card({"enabled":True})
        with patch("microphone.subprocess.Popen") as spawn:
            self.assertEqual("error",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            spawn.assert_not_called()


class IntegrationTests(unittest.TestCase):
    def test_registration_and_image(self):
        self.assertIn("plugins.append(MicrophonePlugin(", (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertIn("name: microphone,", (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn("microphone.py", (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn("microphone:", (DRIVER/"config.yaml").read_text(encoding="utf-8"))


import io, threading, time, types
from unittest.mock import Mock
class Chunk:
    def __init__(self):
        self.header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=0,nanosec=0))
        self.format=FORMAT
        self.data=b""
def modules():
    a=types.ModuleType("audio_msgs");m=types.ModuleType("audio_msgs.msg")
    m.AudioChunk=Chunk;a.msg=m
    return {"audio_msgs":a,"audio_msgs.msg":m}
def wait_for(predicate):
    deadline=time.monotonic()+1
    while not predicate() and time.monotonic()<deadline: time.sleep(.005)
    return predicate()

class AudioFlowTests(unittest.TestCase):
    def test_capture_real_pcm_bytes_from_fake_process(self):
        nodes=Mock()
        p=Mock()
        p.stdout=io.BytesIO(b"\x01\x00"*320+b"\x01")
        p.stdin=None;p.poll.return_value=None
        card=MicrophonePlugin(nodes,"test",{"enabled":True,"device":"default"})
        with patch.dict(sys.modules,modules()),patch("microphone.subprocess.Popen",return_value=p) as spawn:
            card.dispatch("start",{})
            self.assertTrue(wait_for(lambda:card.frames==1))
            card.worker.join(1)
            message=card.publisher.publish.call_args.args[0]
            self.assertEqual(FORMAT,message.format)
            self.assertEqual(b"\x01\x00"*320,message.data)
            self.assertEqual(1,card.publisher.publish.call_count)
            self.assertFalse(card.dispatch("info",{})["capture_timestamp_trusted"])
            self.assertEqual("idle",card.dispatch("stop",{})["state"])
            spawn.assert_called_once()
            p.terminate.assert_called()

if __name__=="__main__": unittest.main()
