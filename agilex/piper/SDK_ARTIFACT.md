# Pinned PiPER SDK artifact and COS migration dependency

The SDK ZIP is an appropriate project COS build artifact. The current implementation does not claim it has already migrated.

## Verified artifact

- Official source: https://github.com/agilexrobotics/piper_sdk/archive/8d4dc29bd6e753066dedee235c008e90ecb2ab4a.zip
- SDK commit: 8d4dc29bd6e753066dedee235c008e90ecb2ab4a
- ZIP size: 732413 bytes
- SHA256: 89dfa296331abc04b8d7ca5ebbc4dbe21bed44e521e85e8c4716a81e41305c29
- Suggested object filename: piper_sdk-8d4dc29bd6e753066dedee235c008e90ecb2ab4a.zip
- Project artifact prefix: https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/

The local archive was rechecked against the above size/hash on 2026-10-14. Upload it as the identical bytes; do not repackage the SDK or change the pinned commit during this gate fix. Its license remains in the source distribution. Do not commit the ZIP or credentials.

## Concrete outstanding dependency

No existing approved COS URL for this exact object, authenticated upload method or bucket write authorization has been supplied to this task. The available repository examples provide public download URLs for other vendors, not PiPER's ZIP or a means to upload it. The local environment has no coscli/tccli executable. Knowing a public bucket prefix does not establish that this specific object exists or grant an authenticated write path. The user previously scoped SDK COS work as separate maintenance; a verified uploaded URL has now been requested in response to review.

This is an access/artifact-publication dependency, not a claim that COS technically cannot host the ZIP. The P0 motion-gate repair can be independently reviewed while this remains outstanding. A maintainer with bucket upload access should publish the verified object and provide its public URL. No guessed or unverified URL has been installed as a build default, because that would break clean builds.

## Completing the migration

1. Upload the exact pinned ZIP through the project's authorized artifact publication workflow.
2. Download the public object and verify the SHA256 above before using it.
3. Replace the Dockerfile PIPER_SDK_URL default and requirements.txt direct URL with that verified address; keep the existing hash.
4. Retain the Dockerfile build ARG so infrastructure can choose the approved artifact; keep no-cache installation and same-layer temporary-file cleanup.
5. Request a clean Bot build and check its architecture before any robot deployment.

The optional AMD64 CI path now forwards `PIPER_SDK_URL` from its build environment to the existing Dockerfile argument. It accepts only an HTTPS URL without a hash fragment, preserving the fixed SDK hash. The same pinned archive has also been verified through the official GitHub codeload endpoint. This is a transport alternative, not an approved COS migration.

Current builds retain the working pinned official source and hash verification. An uploaded object can be exercised using PIPER_SDK_URL without changing robot control or adding a dependency. This review response documents a deferral; it does not mark the COS finding fixed.

## Review follow-up (2026-12-08)

The documented candidate object returned HTTP 404 on the workstation. Its URL is not a verified build source. The pinned SDK ZIP from official codeload has the required SHA256; an authorized maintainer must upload the identical bytes to the approved COS location and provide a verified URL. This is still a blocking artifact-policy dependency, not a completed migration. Do not switch the default to an unverified address.

## AMD64 image footprint (review evidence, 2026-12-08)

The existing project ROS base (the pinned digest in the Dockerfile and the registry's `ros-base:latest`) was inspected using the registry and both resolve to linux/arm64. Neither is a native AMD64 replacement. The pinned official ROS Humble AMD64 image resolves to linux/amd64; the inspected base and an earlier successful configuration-only candidate have the following results:

| Package | Pinned AMD64 base | Successful candidate | Reason |
|---|---|---|---|
| python3-pip | absent | 6913 KiB | Installs the pinned Python dependencies during the build |
| libusb-1.0-0 | absent | 144 KiB | RealSense native library links libusb-1.0.so.0 (verified by ldd) |
| ros-humble-rmw-fastrtps-cpp | present | 352 KiB | ROS DDS; reused, not reinstalled |
| ros-humble-sensor-msgs | present | 4378 KiB | ROS sensor messages; reused, not reinstalled |

The missing-package loop only passes the first two packages to apt. Pip's additional dependencies include python3-setuptools and python3-wheel. The measured APT layer is approximately 17 MB according to docker history (layer filesystem size, not compressed transfer size). The base and earlier successful candidate report 266,888,499 and 356,651,872 bytes respectively in Docker inspect on Docker 29.1.3. The difference includes all Driver files and Python dependencies and must not be attributed solely to APT. The measured APT lists directory was 4 KiB after cleanup. No new runtime libraries beyond the existing dependency list are introduced by the mirror repair. The ARM64 path retains its pinned base and only installs a package if missing. The measurement is from the successful pre-review-fix AMD64 build, not a claim that the latest clean build succeeded. The later mirror-repair build passed APT but timed out fetching the SDK from GitHub.

The COS artifact remains a merge blocker: a second read-only check returned HTTP 404 for the documented candidate and two vendor-subdirectory variants. The verified original archive is 732413 bytes with the SHA256 above. No authorized upload interface or credentials have been provided; do not substitute a guessed URL. Once an authorized maintainer publishes the exact archive, verify the downloaded bytes, switch both default URLs and add the COS-prefix regression.

For an additional ARM64 regression check, Registry manifest compressed layer sizes sum to 316,726,532 bytes for existing release.261208.99a535e, 316,735,316 for the first PR build release.261208.05b6043, and 316,735,282 for the second PR build release.261208.afe712c (30 layers each). The latest differs from the existing release by 8,750 bytes (~0.0028%); these are distinct source revisions, not a controlled same-source size comparison. No new substantial ARM64 image growth is observed.
