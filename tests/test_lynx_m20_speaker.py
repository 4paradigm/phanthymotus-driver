import sys, unittest
from pathlib import Path
from unittest.mock import patch
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from speaker import SpeakerPlugin
from audio_common import FORMAT, MESSAGE_TYPE, command, FRAME_BYTES
class Tests(unittest.TestCase):
    def card(self,cfg):
        return SpeakerPlugin(None,cfg)
    def test_contract(self):
        card=self.card({})
        definition=card.get_tool()
        self.assertEqual("speaker",definition["name"])
        self.assertEqual(FORMAT,definition["topic_in"][0]["format"])
        self.assertEqual(MESSAGE_TYPE,definition["topic_in"][0]["message_type"])
        self.assertEqual("idle",card.dispatch("info",{})["state"])
    def test_disabled_and_boot_no_process(self):
        card=self.card({})
        with patch("speaker.subprocess.Popen") as spawn:
            card.start()
            self.assertEqual("error",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            spawn.assert_not_called()
        self.assertEqual("idle",card.dispatch("stop",{})["state"])
    def test_explicit_device(self):
        self.assertEqual(["aplay","-q","-D","plughw:CARD=USB,DEV=0","-t","raw","-f","S16_LE","-r","16000","-c","1"],command("aplay","plughw:CARD=USB,DEV=0"))
        for value in [None,"","bad; command","/tmp/device"]:
            with self.assertRaises(ValueError): command("aplay",value)
        self.assertEqual(640,FRAME_BYTES)
    def test_missing_device(self):
        card=self.card({"enabled":True})
        with patch("speaker.subprocess.Popen") as spawn:
            self.assertEqual("error",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            spawn.assert_not_called()
    def test_invalid_topic(self):
        card=self.card({"enabled":True,"device":"default"})
        with patch("speaker.subprocess.Popen") as spawn:
            self.assertEqual("error",card.dispatch("start",{"input_topic":"not_absolute"})["state"])
            spawn.assert_not_called()


class IntegrationTests(unittest.TestCase):
    def test_registration_and_image(self):
        self.assertIn("plugins.append(SpeakerPlugin(", (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertIn("name: speaker,", (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn("speaker.py", (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn("speaker:", (DRIVER/"config.yaml").read_text(encoding="utf-8"))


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
    def test_pcm_queue_and_stop(self):
        nodes=Mock()
        p=Mock()
        p.stdin=io.BytesIO();p.stdout=None;p.poll.return_value=None
        card=SpeakerPlugin(nodes,{"enabled":True,"device":"default"})
        with patch.dict(sys.modules,modules()),patch("speaker.subprocess.Popen",return_value=p) as spawn:
            self.assertEqual("running",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            callback=nodes.core.create_subscription.call_args.args[2]
            good=Chunk();good.data=b"\x02\x00"*320
            bad=Chunk();bad.data=b"\x01"
            callback(bad);callback(good)
            self.assertTrue(wait_for(lambda:card.frames==1))
            self.assertEqual(good.data,p.stdin.getvalue())
            self.assertEqual(1,card.dropped)
            self.assertEqual("running",card.dispatch("start",{"input_topic":"/test/pcm"})["state"])
            self.assertEqual("idle",card.dispatch("stop",{})["state"])
            nodes.core.destroy_subscription.assert_called_once()
            spawn.assert_called_once()
            p.terminate.assert_called()

if __name__=="__main__": unittest.main()
