# The step the face card runs on the motion board

`agent.py` runs on the Cruzr Y1 motion board, as the maintenance account
`3rbadm`, once for each upload or delete of the face card. The driver logs in,
sends this program with the login and starts it with the step and its
arguments; it does what is to be done over adb and is gone when it is done.

Nothing of the driver is kept on the board and no service runs there. The one
thing left behind is the record of the files this agent installed,
`~/face-board/installed.json` in the maintenance account's home, which is what
lets the agent delete only files it installed itself. A file being uploaded is
kept in the same folder for as long as the upload takes.

## Steps

Each step answers with one line of JSON on its output: `{"ok": true, ...}`, or
`{"ok": false, "error": "<code>"}` when it could not be done.

- `upload <name> <sha256>`: the file comes in on the standard input. It is
  pushed to the screen's `/oem/resource/<name>.mp4`, checked on the screen by
  its SHA-256, and the name is recorded. A file that does not match is taken
  off the screen again.
- `delete <name>`: remove a file this agent installed. The name is taken off
  the record only once the screen's listing shows the file is gone.
- `files`: the files on the screen, the names recorded as installed, and how
  the screen was told out.

## How the head screen is told out

Nothing is set for each robot. The screen is the adb device of USB type
`2207:0011`, else the one on USB port `1-4` of the motion board, else the only
adb device when there is exactly one.

## Errors

`screen_not_found:<why>` when the screen cannot be told out (`no_device_connected`,
`adb_did_not_answer`, `several_devices_look_like_the_screen`,
`none_of_the_devices_is_the_screen`); `screen_timeout` when adb did not answer;
`screen_push_failed`, `screen_verify_failed`, `screen_remove_failed`,
`screen_unavailable` for the step that could not be done; `file_not_installed`
for a delete of a name the record does not hold.

## On this machine

```
python3 agent.py files
python3 agent.py delete zz_old
python3 agent.py upload zz_new <sha256> < zz_new.mp4
```
