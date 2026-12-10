# Q1 firmware speech interfaces

These three ROS definitions were read from the Q1 controller on
2026-12-10: `/robot/software/aimrt_pulsecore/bin/share/aimdk_msgs/{msg,srv}/`.
They supplement the pinned public SDK, using the existing Q1 interface build.
Only trailing whitespace is removed in the committed files; fields, constants and
comments are preserved. Hashes below identify the original source bytes.
No vendor binaries, credentials or SDK archive are included.

| Definition | SHA-256 of source bytes |
| --- | --- |
| msg/TtsStatus.msg | d90797bdf4b1d303e5df06b650c679c872e186bb19cfb4023f9cfe3889cdbf07 |
| msg/TtsStatusType.msg | dff5ad52c8ba29e8ace2906add7e54bec9325805b6fa0756bca4f04817e7097a |
| srv/StopTtsTraceId.srv | 9f8c34b7b5eee66808da4350dcb493d96260c2c599f39a73b44e054a0217be07 |

Live DDS discovery confirmed `/interaction/tts_status` (`aimdk_msgs/msg/TtsStatus`)
and `/aimdk_5Fmsgs/srv/StopTtsTraceId` on the controller's `aimrt_agent_node`.
Only matching domain/trace events are terminal: END=3, STOP=4, ERROR=5.
UNKNOWN/NOT_INQUE are not evidence of completion. The manufacturer's END constant
is spelled `TTS_STATUE_TYPE_END`; preserve it for interface compatibility.
Stop RPC acceptance does not complete speech; its terminal state must still arrive.
Missing events expire as an error, never successful completion.
