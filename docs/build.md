# Build and test

## Native tests: no device or vendor SDK needed

On Linux with Python 3 and GCC:

```sh
python3 tools/test_native.py
```

This builds portable protocol, control, calibration, display, and OTA fixtures
with strict warnings and again with address/undefined-behavior checks. It does
not contact hardware. GitHub Actions runs the same set. This is not the full lab
suite: some peripheral models and captured-data replays need private fixtures.

## CIU32 application build

Use Linux with Python 3.11+, native GCC, and GNU Arm Embedded tools
(`arm-none-eabi-gcc`, `objcopy`, `nm`, `objdump`). Obtain the **CIU32L071 vendor
SDK separately**. Its project directory must contain `Drivers/CMSIS/Core/`
and `Drivers/CMSIS/Device/ciu32l071.h`.

Set `CIU32_SDK` to the SDK project folder:

```sh
export CIU32_SDK='/absolute/path/to/CIU32L071 EclipseExampleProject'
python3 firmware/build.py \
  --flash-application \
  --controller-revision 57 \
  --development-link-only
```

Output is `firmware/build-application/replacement-core.bin`, an ELF, and a
manifest containing hashes/test results. This command does **not** flash a head.
`--development-link-only` skips the full application tests; do not release its
image. The full lab model run also needs `unicorn`, `pyelftools`,
and recorded fixtures. Do not use bench-motor options on a mounted or unattended
head.

Releases 54 and later use `--deep-sleep` to enter STOP once the display is off and the
valve is idle. Local builds without the flag use light sleep. The full test
run checks wake from the radio, both dial directions, the button, and the timer.
Standby current and battery life have not been measured for this release.

On a runtime radio or STOP fault, the controller verifies motor shutdown and
requests one recovery reboot if flash is idle and outside OTA. It retains the
fault code in SRAM and uses light sleep after that reboot. A reset does not
start the motor. In build 57, a successful radio reply after the first minute
of uptime and a safe idle state re-arm recovery. Before that, a repeat fault
stops the controller. The linked tests inject both
fault classes and check that the recovered controller answers a radio command.

Controller 56 also uses that recovery reboot for a display fault. It checks
the motor is off first and does not restore an interrupted move. If the
display fails again, the head reports Off and a fault. It can still receive
an OTA when the motor, display and shared peripherals have been released.

Controller 55 keeps calibration and position through ordinary STOP. On a
firmware-requested recovery reset, it also restores the most recent stopped
position and calibrated travel times from a one-use RAM record. It still boots
Off. A power loss, move interrupted in progress, missing or damaged record, or
firmware update requires a fresh reference. This does not write flash on moves.
SWD-only mounting commands are excluded from the normal build; use
`--mount-bench --development-link-only` for an off-radiator lab image.

### Motor feedback and lost position

The W600 estimates travel from motor run time. Back-EMF samples during drive
pauses confirm shaft rotation, not pin position or water flow. A slipping
gear can still turn the motor without moving the pin.

Build 57 requires sustained rotation on normal moves. A stop before 75% of
the planned trip cannot establish an endpoint. After unexpected resistance
or missing motion, the controller discards the position and stops the drive.
If heat is still requested after a two-second rest and the driver stopped
cleanly, it can run one mounted calibration. It tries the other direction
if the initial probe cannot move. Both directions must produce repeatable
strokes at least 75% as long as their previous calibrated times.

The search is limited to six minutes. Off cancels it. Failure leaves the
position unknown; another automatic attempt requires a successful move at
least 30 minutes after the calibration began. A manual calibration remains
available. While awake, the controller repeats progress every minute and
settled positions every four minutes. These reports do not wake the display.

## Update authorization and packaging

The **Package release OTA** workflow runs when a release is published. Create a
draft release, attach exactly one `w600-controllerREVISION.bin` and its entry in
`SHA256SUMS`, then publish. CI downloads the pinned stock 2848 donor, verifies
both inputs, and attaches the `.ota`, packaging manifest, OTA checksum, and
single-file `w600_custom.mjs` converter.
Existing assets must match; CI refuses to replace different files.

To package an existing release, run the workflow manually with its release tag.
This job packages an already compiled application. Source compilation still
requires the vendor SDK described above.

For local packaging, download the [stock 2848 donor](https://raw.githubusercontent.com/Koenkk/zigbee-OTA/master/images/Lumi/20260626190610_OTA_lumi.airrtc.aeu005_0.0.0_2848_20260623_071869.ota)
as `W600-2848.ota`, then run:

```sh
python3 tools/package_ota.py --stock W600-2848.ota \
  --image w600-controller57.bin --revision 57 --output w600-custom57.ota
```

The packer checks the donor's pinned SHA-256 and keeps its radio payload
unchanged. Firmware dumps and the vendor SDK are not included in the source.

Persistent builds always include follow-up OTA. The builder seals the image's
W600 identity, revision, OTA capability and SHA256; the packer verifies these
without changing the image. No next-image hash or special enable flag is needed.
Use a higher controller revision for each update (46–255).

The receiver trusts the paired Zigbee network, checks the whole staged image
again before activation, and restarts after a successful update. These are
integrity checks, not a firmware signature. Keep the Zigbee network trusted.
