# Install And Get Started

![An illustrated laptop connects to an onboard-compute board in Sensoraia yellow, black and white.](images/chapter-install.png){ .chapter-art }

Welcome to Sensoraia. This guide takes you from a fresh `git clone` to a
running camera service—first on your Linux PC while your aircraft stays safely
indoors, and then on MORA. The Pi Zero 2 W is our reference board, not a cage;
stop after simulation if that is all you need today, or deploy onboard when
ready. New to MORA, USHER or the abbreviations? Keep the
[Sensoraia glossary](glossary.md) ([installation terms](glossary.md#installation-and-operation))
handy.

### Fresh-Clone Quick Reference

Once the [one-time PC packages](#2-install-pc-dependencies) are installed, the
whole daily workflow fits on a sticky note:

```sh
git clone https://github.com/OpenUAS/sensoraia.git ~/develop/sensoraia
cd ~/develop/sensoraia

make all                                # Build all 27 PC + ARM64 binaries (no MORA needed)
make native && ./kickstart.sh           # Prepare local Paparazzi Center simulation
make mora-package                       # Build & verify the MORA release offline
make mora-deploy                        # Build, upload & start CAMERA from camera.conf on MORA
make mora-deploy CAMERA=diplacam        # Full suite, start a chosen camera on MORA
make mora-deploy MORA_PROFILE=diplacam  # Fast ~26 MB Diplacam-only upload to MORA
```

## Before You Start

| For this task | You need |
| --- | --- |
| Build PC applications | Linux, a C/C++ toolchain and the dependencies below |
| Run a simulated flight | A working Paparazzi NPS installation and the example aircraft configuration |
| Deploy onboard | A compatible Linux compute board; the current ready-made reference is Raspberry Pi Zero 2 W with 64-bit Raspberry Pi OS Trixie |
| Capture from hardware | Your camera or USB microphone, correct cables and its runtime packages |

The Pi is the deliberately modest starting point for resource planning, not
the definition of MORA. Current ARM64 build and package instructions are for
Raspberry Pi OS Trixie on that board. Other boards need matching binaries,
runtime libraries, sensor drivers and interface configuration; verify their
combined memory and processing capacity with the services you intend to run.

These examples use `~/develop/sensoraia`, SSH user `air`, host
`theatre.local` and install directory `/home/air/sensoraia`. Change them to
match your machine. The packaged service currently runs as `air`; if you
choose another account, review the service template before packaging.

Connect camera ribbon cables only with power off. For UART, use **3.3 V
logic**, crossed TX/RX and a common ground.

## Build On Your PC

![Four steps: prepare and build on the PC, package the matching files, then activate the release on MORA.](images/installation-path-illustration.png){ .field-guide-wide loading=lazy decoding=async }

![Portrait illustration of the four-step PC-build-to-MORA deployment path.](images/installation-path-illustration-mobile.png){ .field-guide-tall loading=lazy decoding=async }

### 1. Prepare The Source Checkout

Clone the repository (`make` automatically fetches and checks the pinned
OpenCV `4.14.0` submodule in `ext/opencv` on first build):

```sh
git clone https://github.com/OpenUAS/sensoraia.git ~/develop/sensoraia
cd ~/develop/sensoraia
make help
```

All product builds, Paparazzi demo airframes, flight plans, and simulation
sessions live right here. `make help` lists every target whenever memory fails.

### 2. Install PC Dependencies

On a Debian/Ubuntu development PC, start with:

```sh
sudo apt update
sudo apt install build-essential cmake meson ninja-build pkg-config \
  gcc-aarch64-linux-gnu g++-aarch64-linux-gnu \
  git curl ca-certificates gnupg openssl patch python3 python3-venv python3-jinja2 python3-yaml \
  libasound2-dev \
  rsync openssh-client
```

These are development-PC packages, installed once. The cross-compilers let
the same PC build the ARM64 applications as well as native applications.
Standard Debian/Ubuntu GCC toolchains (**GCC 13, 14, 15, and 16+**) work out
of the box without pinning a compiler package; if multiple versions are
installed, `GCC_VERSION=<major>` (for example `make all GCC_VERSION=14`)
selects a specific toolchain across native and ARM64 targets, and compiler
switches automatically refresh CMake, SDK, and LTO caches without `make clean`.
Dynamic ARM64 binaries link against the prepared Raspberry Pi OS Trixie
sysroot (`GLIBC <= 2.41`, `GLIBCXX <= 3.4.33`, `CXXABI <= 1.3.15`) and are
ABI-checked during packaging, so newer PC distributions deploy cleanly to MORA.
No preinstalled `libcamera-dev`, private camera checkout or manual copying of
camera headers is required: the normal build compiles its pinned native
camera library from source into the checkout's private build area.

The first build needs Internet access to fetch checked source archives,
build-tool Python packages and signed Raspberry Pi OS Trixie SDK packages (no
`sudo` or switched-on MORA required). Later builds reuse everything offline
unless you run `make clean` (`make clean-apps` keeps the downloaded SDKs).

### 3. Build Native And ARM64 Applications

From the checkout root, let your PC cores do their thing:

```sh
make all
```

`make all` prepares any missing dependencies, then compiles **every Sensoraia
application** for both PC and ARM64 using all CPU cores automatically—no `-j`
flags or individual module targets to memorize. OpenCV `4.14.0` (`ext/opencv`),
YAML support, the native camera library, and OpenCV's bundled IJG JPEG codec
all build from pinned local sources; no system JPEG dev package or OpenCV
image-codec module is needed. Everything happens on your PC with MORA powered
off or still in the mail.

**Success looks like:** a final list of every executable followed by:

```text
Complete Sensoraia suite: 27 executables verified.
```

The build exits with an error if a required application is missing. A few
completed compiler commands are not the completion report for the whole suite.

| Built Application | PC Output | ARM64 Output |
| --- | --- | --- |
| USHER | `usher` | `usher-arm64` |
| SODA | `bin/soda` | `bin/soda-arm64` |
| Camera lens tool | `bin/camera_lens` | `bin/camera_lens-arm64` |
| PANGEA | `bin/pangea` | `bin/pangea-arm64` |
| LWIRcam | `bin/lwircam` | `bin/lwircam-arm64` |
| LWIR calibration | `bin/lwir_calibrate` | `bin/lwir_calibrate-arm64` |
| EARcam | `bin/earcam` | `bin/earcam-arm64` |
| Acoustic heatmap replay | `bin/ear_heatmap_replay` | `bin/ear_heatmap_replay-arm64` |
| LOOMcam | `bin/loomcam` | `bin/loomcam-arm64` |
| AIcam native photo worker | `bin/aicam` | `bin/aicam-arm64` |
| Spottercam | `bin/spottercam` | `bin/spottercam-arm64` |
| CHDKbridge | `bin/chdkbridge` | `bin/chdkbridge-arm64` |
| Diplacam | `bin/diplacam` | `bin/diplacam-arm64` |
| Acoustic heatmap overlay | `bin/ear_heatmap_overlay` | PC-only tool |

AIcam and CHDK camera backends are integrated into USHER. The native AIcam
photo worker and CHDKbridge can also be used separately. Building an application does not enable
its sensor, install a model or start a service. Choose its guide below for
the appropriate hardware, configuration and example workflow.

**You should now have:** `usher` at the project root and camera applications
in `bin/`. Check without opening any hardware:

```sh
./usher --version
./bin/lwircam --version
./bin/pangea --version
make suite-check
```

Run `make all` again for normal updates; unchanged files and dependencies
are reused. To cap parallel jobs, use `make -j4 all`; `make -j1 all` is serial.
An intentional full cleanup is:

```sh
make clean
make all
```

`make clean all` is also ordered safely. Cleaning removes generated binaries,
SDKs and build caches, so the next build downloads and prepares them again.
It does not remove your installed PC prerequisite packages or source checkout.
Use `make -B all` when you want to force rebuilding without deleting SDKs.

A build error is not a request to run `make clean`. The useful part is usually
the first compiler or dependency error; the last line just reports that Make
is disappointed too. See [If Something Stops](#if-something-stops).

## Try It Without Hardware

### Fly A Full Simulation In Paparazzi Center

With Paparazzi already installed at `~/paparazzi`, run `./kickstart.sh` once
from the Sensoraia root to link the supplied flight plans, airframes, and
unified control panel into `~/paparazzi/conf/`:

```sh
make native
./kickstart.sh
cd ~/paparazzi && ./paparazzi
```

In **Paparazzi Center**, select your camera aircraft (such as
`Easystar_3_SPOTTERCAM`, `Easystar_3_AICAM`, `Easystar_3_LWIRCAM`,
`Easystar_3_CHDKCAM`, `Easystar_3_EARCAM`, `Easystar_3_LOOMCAM`,
`Easystar_3_MIMIC`, or `Bebop_DIPLACAM`),
pick target **nps**, and click **Build**. Then open the **Session** tab, select
the matching **Sensoraia \<Camera\> NPS** session, and click **Execute**. The
session starts USHER for you—do not start local USHER separately. Follow the
step-by-step [simulation walkthrough](../examples/paparazzi/README.md).

### Start Standalone Local USHER

```sh
bash examples/paparazzi/run_local_demo.sh --camera spottercam
```

Leave the terminal open (or edit `CAMERA = ...` in `camera.conf`). USHER creates
`/tmp/usher-sim` and prints capture diagnostics. Stop it with Ctrl+C when
finished; never run it simultaneously with a Center session that already starts
USHER.

### Connect A Simulated Aircraft

Follow [Paparazzi integration](autopilot-integration.md#start-a-simulated-flight-takeoff-to-landing)
to install the supplied plans and select a matching NPS session. That guide
explains which sessions start USHER for you; use either the session-managed
service or the terminal above, never both.

For simulated photographs of real terrain, use [MIMIC](mimic.md#quick-start).
It reads your existing aerial tile cache, renders camera views and saves
photographs. [PANGEA](../modules/pangea/docs/pangea.md) can then map those
saved photographs. Missing imagery is reported rather than invented.

**Success looks like:** a trigger in the simulator, a newly saved JPEG and
a completion message in USHER. A GCS photo marker alone means a request was
admitted, not necessarily that a file was saved.

### Try The Real Board On Your Desk

Once MORA is prepared and deployed, follow the
[laptop-to-MORA FTDI desk test](desk-test.md). Keep the aircraft simulated
while using the real board and cable, first with mock capture and then a
physical camera. The illustrated guide includes the dedicated Center session.

## Prepare The Reference Pi Board

The steps below set up the current Raspberry Pi Zero 2 W reference platform.
For another compute board, use its supported Linux image and adapt the OS,
service, UART and sensor-runtime steps to that board. The board-independent
MORA role does not make Raspberry Pi drivers, GPIO numbers or packages
portable automatically.

1. Install **64-bit Raspberry Pi OS Trixie** and configure networking and SSH.
   Follow the [board setup guide](setup-os-rpi-zero-2w.md).
2. Configure the camera UART on `/dev/serial0`; disable the serial login console.
3. Add the service account to the device groups required by your hardware,
   including `dialout` for UART and the USB/audio groups used by your setup.
4. Install runtime packages for your sensor. For stock AIcam this includes
   the OS camera tools; CHDKbridge needs no extra package, only USB device
   access for the service account.
   The [sensor guide](#choose-your-next-guide) gives the relevant commands.
5. Confirm SSH and architecture from the PC:

```sh
ssh air@theatre.local 'uname -m; ls -l /dev/serial0; df -h /home/air'
```

Expect `aarch64`, an accessible UART device and room for the release and
photographs.

## Deploy To MORA

Deployment always cross-builds on your Linux PC and uploads verified ARM64
binaries—no compiler, Python planner, or development packages are installed on
MORA.

### 1. Choose Your Camera And Package Profile

Set `CAMERA = <name>` in `camera.conf` at the Sensoraia root (`spottercam`,
`aicam`, `lwircam`, `chdk`, `earcam`, `loomcam`, or `diplacam`), **or** pass
`CAMERA=<name>` on the `make` command line without editing any systemd service
file.

Choose between the **full-suite package** and a **single-sensor profile**
depending on whether you are setting up a board or iterating on one sensor:

| Deployment Mode | Command | What Gets Installed & Started On MORA |
| --- | --- | --- |
| **Full suite** (`MORA_PROFILE=default`) | `make mora-deploy MORA_SSH_TARGET=air@theatre.local` | Installs **all** Sensoraia ARM64 applications and models; configures `usher.service` to start the `CAMERA` from `camera.conf` (or `CAMERA=<name>`) |
| **Diplacam-only** (`MORA_PROFILE=diplacam`) | `make mora-deploy MORA_PROFILE=diplacam MORA_SSH_TARGET=air@theatre.local` | Fast ~26 MB upload containing only `usher`, `bin/diplacam`, ONNX Runtime, and `share/diplacam/` models/field; starts Diplacam |
| **LWIR-only** (`MORA_PROFILE=lwircam`) | `make mora-deploy MORA_PROFILE=lwircam MORA_SSH_TARGET=air@theatre.local` | Compact thermal-only upload (`usher`, `bin/lwircam`, `bin/lwir_calibrate`, `bin/soda`, `bin/camera_lens`, and LWIR models); starts LWIRcam |

AIcam, Spottercam, and LOOMcam share the same physical IMX500 sensor; run only
one of them at a time. For Diplacam, `DIPLA_WORKER_CONFIG` selects which worker
INI becomes `/home/air/sensoraia/share/diplacam/example.ini` (defaulting to
`modules/dipla_cam/diplacam-cyberzoo.ini`; pass
`DIPLA_WORKER_CONFIG="$PWD/modules/dipla_cam/diplacam-example.ini"` for the
100 m outdoor profile). See [Choose a camera](usher-camera-pipeline.md#choose-a-camera).

### 2. Deploy And Activate (`make mora-deploy`)

Safe operation is the end user's responsibility. From the Sensoraia root:

```sh
make mora-deploy
```

(`MORA_SSH_TARGET` defaults to `air@theatre.local` and `MORA_INSTALL_DIR`
defaults to `/home/air/sensoraia`; override either—or `CAMERA=<name>` /
`MORA_PROFILE=<name>`—right on the `make mora-deploy` line.)

What `make mora-deploy` does behind the curtain:

1. **Cross-builds and packages (`mora-package`):** Compiles changed ARM64
   binaries against the Trixie SDK, strips debug symbols, bundles matching
   models/descriptors, and writes `SHA256SUMS` (`make mora-package` runs this
   step offline without contacting MORA).
2. **Wakes mDNS and stages over SSH:** Wakes sleeping `*.local` Wi-Fi if needed
   and uploads via `rsync` into `/home/air/sensoraia/.deploy.XXXXXXXX` without
   touching the running installation.
3. **Runs on-board preflight before stopping USHER:** Verifies `SHA256SUMS`,
   shared-library links (`ldd`), ONNX models/descriptors, and worker
   `--version` / `--self-test` checks while `usher.service` stays untouched.
4. **Activates or rolls back automatically:** Backs up the previous release and
   `usher.service` into `$stage/backup`, switches to the new files, reloads
   `systemd`, and starts `usher.service`—restoring `$stage/backup` automatically
   if anything objects.

### 3. Hands-Free Or Interactive `sudo` On MORA

Installing `/etc/systemd/system/usher.service` and restarting `usher.service`
uses `sudo` on MORA:

- **Interactive terminal (default):** When `make mora-deploy` runs in a
  terminal and MORA requires a `sudo` password, deployment automatically opens
  an interactive SSH prompt (`ssh -t`) once before activating the release.
- **Hands-free (no prompt):** Configure passwordless `sudo` for `air`, or save
  the password in `/home/air/pass.txt` (`chmod 600`) as shown in the
  [desk-test automation guide](desk-test.md#optional-full-hands-free-automation-with-homeairpasstxt).
- **Manual or offline activation:** If a prompt was canceled after upload, run
  the one-line recovery in
  [Deployment recovery](usher-camera-pipeline.md#when-sudo-requires-your-password)
  without rebuilding or re-uploading.

### 4. Confirm The Installed Release

```sh
ssh air@theatre.local 'systemctl --no-pager --full status usher.service'
ssh air@theatre.local 'journalctl -u usher.service -n 50 --no-pager'
```

Expect `Active: active (running)` with the `ExecStart=` line matching your
selected camera (`--spottercam`, `--lwircam`, `--diplacam-config ...`, etc.).
Make a bench capture or desk-test session to confirm end-to-end operation
before flight; service startup alone does not confirm camera focus, calibration,
or field accuracy.

To follow live activity on MORA while flying or desk-testing:

```sh
ssh -t air@theatre.local 'journalctl -fu usher.service'
```

Ctrl+C stops log following without stopping `usher.service`.

## Choose Your Next Guide

| What you are setting up | Guide |
| --- | --- |
| Raspberry Pi photographs | [AI Camera](../modules/ai_cam/docs/raspberry-pi-ai-camera.md) |
| Canon USB camera | [CHDKbridge](../modules/chdkbridge/docs/chdkbridge.md) |
| Thermal capture | [LWIRcam](../modules/lwir_cam/docs/lwir-cam.md) |
| Real-camera capture throughput | [Camera Speed Test](camera-speedtest.md) |
| Thermal lens, mounting and temperature checks | [LWIR calibration](../modules/lwir_cam/docs/lwir-calibration.md) |
| Acoustic search | [EARcam](../modules/ear_cam/docs/earcam-loudest-spot-explained.md) |
| Gas, particle and radiation sensing possibilities | [Chemical Vapors and Emissions](chemical-vapors-and-emissions.md) |
| Vehicle detection | [Spottercam](../modules/spotter_cam/docs/spottercam.md) |
| Maps from saved photos | [PANGEA](../modules/pangea/docs/pangea.md) |
| PC simulation or MORA in the loop | [Paparazzi integration](autopilot-integration.md) |

## If Something Stops

| Symptom | Try this first |
| --- | --- |
| Missing or mismatched OpenCV source | Run `make opencv-submodule` (or `make all`); `ext/opencv` must be unmodified OpenCV tag `4.14.0` |
| A build tool or PC header is missing | Rerun the PC prerequisite-install command above, then `make all` |
| Download or archive-signature check fails | Check Internet access and the first download/signature error; rerun `make all` after resolving it |
| Native camera SDK requested after cleaning | Run `make all`; it builds the private native camera dependency from pinned source |
| Missing ARM64 ALSA with a custom SDK | The default SDK includes ALSA; omit custom sysroot overrides for the normal `make all` workflow, or supply the complete matching SDK |
| Only some applications exist | Check the first error and Make's exit status; rerun `make all` and require the final complete-suite report |
| Existing SDK or source directory is rejected | Keep the reported path and error; do not disable checks or copy headers over it. Use an intentional `make clean` followed by `make all` to recreate generated state |
| SSH cannot find MORA | Confirm its actual hostname/IP, Wi-Fi and SSH configuration |
| `sudo: a password is required` | Run `make mora-deploy` from a terminal for an inline prompt, configure `~/pass.txt`, or use the staged activation command |
| UART is missing or busy | Check `/dev/serial0`, serial-console configuration and whether another USHER owns it |
| Service runs but no photograph appears | Check the sensor flag, camera connection, output directory and first relevant journal error |
| Second local instance refused | Stop the existing local USHER; do not delete its endpoint while it is running |
| Geographic result looks wrong | Check calibration, mounting, time/pose evidence and ground reference; GPS coordinates alone do not validate the result |

For capture-specific symptoms and recovery, use the
[camera reference](usher-camera-pipeline.md). Keep the error message, selected
camera, application version and a short log when asking for help. Those four
details save a surprising amount of guesswork.
