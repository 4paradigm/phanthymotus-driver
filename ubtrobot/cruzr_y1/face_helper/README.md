# face-file-helper

A small service for the Cruzr Y1 motion board. The platform driver runs on the
external host and cannot reach the head expression screen, which hangs off the
motion board's USB; this service copies expression files to and from that
screen over adb on the driver's behalf.

The driver puts the helper on the board itself. When the face card starts, the
driver logs in on the motion board with a private key, writes this program to
`~/driver-face-helper/face_file_helper.py` under the maintenance account,
starts it as a plain background process of that account, and reads the token
from `~/face-helper/token`. `face_file_agent.py`, next to this program in the
driver, is what the driver runs on the board to do so. The key is entered once
in the face card's settings, or the deployment provides it; the driver's README
says how, in its section on the face card. For a board with more than one adb
device, the driver passes the head screen's serial from its own setting
`CRUZR_Y1_FACE_HELPER_SCREEN`. Nobody has to install the helper by hand.

What it does:

- `PUT /face/files/<name>` with an mp4 body: push the file to the screen's
  `/oem/resource/<name>.mp4`, verify its SHA-256 on the screen, and record the
  name in `~/face-helper/installed.json`.
- `DELETE /face/files/<name>`: remove a file that this service installed.
- `GET /face/files`: list the files on the screen and the installed names.
  The driver relies on this during `delete`: when it asks for a name this
  service no longer has on record, it reads this listing and only forgets
  the name when the file is not on the screen either. The `files` key must
  therefore stay a JSON list of names. Whoever maintains the robot can also
  call it to check what is on the screen.

What it will not do:

- Accept a request without the token in `~/face-helper/token` (created on
  first start with mode 0600).
- Accept a name other than `[a-z0-9_]{1,32}` or a body over 2 MiB.
- Overwrite or delete one of the vendor's 17 built-in animations, or delete a
  file it did not install itself.
- Report a file as deleted when the screen could not be read to confirm it;
  the name stays recorded so the request can be repeated.

It runs as the unprivileged maintenance user, listens on port 18760, and only
acts when called. It does not change any vendor program or configuration. By
default it listens on every interface; a robot can narrow that with the
environment variable `FACE_HELPER_BIND` (for example `192.168.1.112`) without
editing the service. The screen's adb serial comes from the environment:
`CRUZR_Y1_FACE_HELPER_SCREEN` in the driver's deployment, which the driver
passes on when it starts this program, or `FACE_HELPER_SCREEN` here when the
helper was installed by hand. When it is not given and exactly one adb device
is connected, that one is used. With no device connected, upload and delete
answer `screen_not_found:no_device_connected`; with more than one, they answer
`screen_not_found:several_devices:set_CRUZR_Y1_FACE_HELPER_SCREEN`, and the
serial has to be set on that robot.

The token is sent as a plaintext bearer header over the robot's internal
network, the same protection the vendor's own services on that network rely on.
Each request has its own temporary file and a 30 s limit, so two uploads at
once do not interfere and a stalled client does not hold a server thread.
An adb call may not outlast its request: every call made for an upload or a
delete is given the time the request has left, which is 25 s at most and
less with each call made. A whole request is capped at 25 s, below the
driver's 30 s wait; a screen that hangs is answered as `screen_timeout`
(504) or a 502 error instead of the connection being dropped.

## By hand instead

The driver needs none of this. It is kept for a board where the helper is to
run as a system service that someone manages.

Install (once, on the motion board): `sudo bash install.sh`, then copy
`~3rbadm/face-helper/token` to the external host as
`/opt/phanthy-motus/data/cruzr_y1/face-helper.token` with mode 0600. The
driver then uses that service and that token as they are.

Uninstall: `sudo bash uninstall.sh`. It removes the service and its copy of the
program. Files already on the screen are left in place, and so are the token
and the record of what the helper installed: the helper the driver starts uses
the same two, so a file uploaded one way can be deleted the other.
