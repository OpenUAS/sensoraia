# sensoraia

**Live airborne sensing and AI, with a clear path from PC simulation to onboard use.**

Sensoraia brings camera capture, neural inference, thermal and acoustic sensing
together around **USHER**, its camera-compute service. **MORA** is the onboard
computer: a Raspberry Pi Zero 2 W running 64-bit Raspberry Pi OS Trixie.
The flight controller retains flight control; USHER handles sensor work and
exchanges requests and results through the integration protocol.

![Illustrated Sensoraia architecture: flight controller, USHER on MORA and sensor applications.](docs/images/system-overview-illustration.png)

## Your Three-Step Path From Laptop To Sky

You do not need a solder iron, a camera, or an airfield to try Sensoraia today:

1. **Simulate locally on your PC** — fly a full mission from takeoff to landing in Paparazzi Center while your real propeller stays safely in its box.
2. **Desk-test with MORA** — plug MORA into your laptop with one FTDI cable so the simulated aircraft talks over real 3.3 V UART wires to real USHER and your physical sensor on the bench ([FTDI Desk Test](docs/desk-test.md)).
3. **Fly onboard** — connect MORA's UART to your Paparazzi flight controller and fly the exact same software and protocol you already proved on your desk.

## Start Here (Fresh Clone To First Flight Or Deploy)

Install the one-time [PC packages](docs/README.md#2-install-pc-dependencies) on
your Debian/Ubuntu machine (GCC 13, 14, 15, and 16+ all work out of the box—no
compiler version gymnastics), then clone and step inside:

```sh
git clone https://github.com/OpenUAS/sensoraia.git ~/develop/sensoraia
cd ~/develop/sensoraia
```

From this directory, pick whichever adventure matches the hardware on your desk:

### 1. Build Everything (PC + MORA ARM64, No MORA Needed)

```sh
make all
```

Go grab a sip of coffee while your CPU cores stretch their legs. `make all`
fetches the pinned OpenCV `4.14.0` submodule and Raspberry Pi OS Trixie SDK
automatically (no `sudo` needed), builds every PC and ARM64 binary, and finishes
with a cheerful `Complete Sensoraia suite: 27 executables verified.`

### 2. Fly In Simulation Right Now (Propeller Stays Safely In Its Box)

With Paparazzi installed at `~/paparazzi`:

```sh
make native
./kickstart.sh
cd ~/paparazzi && ./paparazzi
```

In **Paparazzi Center**, select your aircraft (for example **`Bebop_DIPLACAM`**
or **`Easystar_3_SPOTTERCAM`**) with target **`nps`**, click **Build**, then
open **Session**, choose **`Sensoraia Diplacam NPS`** (Cyberzoo default; or
**`Sensoraia Diplacam Outdoor NPS`** / **`Sensoraia Spottercam NPS`**), and
click **Execute**. No MORA board or camera required—and if you later plug in a
MORA FTDI cable, the desk session talks to real USHER over real UART wires.

### 3. Deploy To MORA In One Command (When On MORA's Wi-Fi)

```sh
make mora-deploy
```

That single command cross-builds any changed ARM64 files, checks Trixie library
compatibility, wakes `air@theatre.local`, uploads the release, asks once for
your MORA `sudo` password if needed, and starts `usher.service` (rolling back
automatically if any on-board self-test objects). Handy one-liners:

```sh
make mora-deploy CAMERA=diplacam        # Full suite, start Diplacam (or lwircam, chdk, earcam, ...)
make mora-deploy MORA_PROFILE=diplacam  # Fast ~26 MB Diplacam-only upload & service
make mora-deploy MORA_SSH_TARGET=air@192.168.1.42  # Custom MORA IP or hostname
make mora-package                       # Build & verify the MORA release offline (away from Wi-Fi)
```

## Choose Your Camera

Selecting which camera Sensoraia runs is one choice in each workflow:

| Camera / Module | MORA (`camera.conf` or `make mora-deploy CAMERA=...`) | Paparazzi Center Aircraft & Session | Module Guide |
| --- | --- | --- | --- |
| **Spottercam** *(default)* | `CAMERA = spottercam` | `Easystar_3_SPOTTERCAM` / **Sensoraia Spottercam NPS** | [modules/spotter_cam/](modules/spotter_cam/README.md) · [Guide](modules/spotter_cam/docs/spottercam.md) |
| **AI Camera** (plain photos) | `CAMERA = aicam` | `Easystar_3_AICAM` / **Sensoraia AIcam NPS** | [modules/ai_cam/](modules/ai_cam/README.md) · [Guide](modules/ai_cam/docs/raspberry-pi-ai-camera.md) |
| **LWIRcam** (thermal) | `CAMERA = lwircam` | `Easystar_3_LWIRCAM` / **Sensoraia LWIRcam NPS** | [modules/lwir_cam/](modules/lwir_cam/README.md) · [Guide](modules/lwir_cam/docs/lwir-cam.md) |
| **CHDKbridge** (Canon USB) | `CAMERA = chdk` | `Easystar_3_CHDKCAM` / **Sensoraia CHDKcam NPS** | [modules/chdkbridge/](modules/chdkbridge/README.md) · [Guide](modules/chdkbridge/docs/chdkbridge.md) |
| **EARcam** (acoustic) | `CAMERA = earcam` | `Easystar_3_EARCAM` / **Sensoraia EARcam NPS** | [modules/ear_cam/](modules/ear_cam/README.md) · [Guide](modules/ear_cam/docs/earcam-loudest-spot-explained.md) |
| **LOOMcam** (visual return) | `CAMERA = loomcam` | `Easystar_3_LOOMCAM` / **Sensoraia LOOMcam NPS** | [modules/loom_cam/](modules/loom_cam/README.md) · [Guide](modules/loom_cam/docs/loom-cam.md) |
| **Diplacam** (8-point planner) | `CAMERA = diplacam` | `Bebop_DIPLACAM` / **Sensoraia Diplacam NPS** | [modules/dipla_cam/](modules/dipla_cam/README.md) · [Guide](modules/dipla_cam/docs/diplacam.md) |
| **PANGEA** (photo mapping) | Offline / live `--pangea` | `Easystar_3_MIMIC` / **Sensoraia MIMIC PANGEA NPS** | [modules/pangea/](modules/pangea/README.md) · [Guide](modules/pangea/docs/pangea.md) |

| Your next step | Guide |
| --- | --- |
| Understand the suite and choose a sensor | [About Sensoraia](docs/index.md) |
| Install, build, choose a camera, or deploy to MORA | [Install And Get Started](docs/README.md) |
| Fly a start-to-landing Paparazzi simulation or add the module to your aircraft | [Autopilot Integration](docs/autopilot-integration.md) · [Simulation Manual](examples/paparazzi/README.md) |
| Run a laptop-to-MORA FTDI hardware-in-the-loop desk test | [FTDI Desk Test](docs/desk-test.md) |
| Calibrate thermal measurements | [LWIR Calibration](modules/lwir_cam/docs/lwir-calibration.md) |
| Reconstruct a map from saved photos | [PANGEA](modules/pangea/docs/pangea.md) |
| Capture, inspect results, or tailor/create a module | [Capture With USHER](docs/usher-camera-pipeline.md) |
| Look up unfamiliar names and abbreviations | [Glossary](docs/glossary.md) |

## What You Can Use

| Application | Role |
| --- | --- |
| Spottercam | IMX500 image capture and image-space vehicle detections |
| LWIRcam | Thermal capture and temperature-processing workflows |
| EARcam | Acoustic sensing and sound-source estimates |
| CHDKbridge | Canon CHDK camera control and photo capture |
| PANGEA | Map reconstruction from saved, positioned photos |
| Diplacam | Experimental neural eight-point planning |
| LOOMcam | Experimental visual-return integration; a trained homing model is not included |

Spottercam's image boxes need projection and the appropriate target integration;
the PC demo includes its waypoint companion. Live follow-up depends on the
installation and flight plan. Sensor calibration, timing and
field accuracy need application-specific validation. Live operation is not a
guaranteed hard real-time deadline.

## Build Details & Everyday Make Commands

Install the [PC dependencies](docs/README.md#2-install-pc-dependencies)
once. Everything builds from the Sensoraia root:

```sh
make help           # List all build, camera, package, and deploy targets
make all            # Build & verify all 27 PC + ARM64 executables
./usher --version   # Quick smoke check without opening hardware
```

- **Zero manual SDK hunting:** `make all` initializes the pinned OpenCV `4.14.0`
  submodule (`ext/opencv`), builds the pinned native camera library from source,
  and downloads the signed Raspberry Pi OS Trixie ARM64 sysroot automatically;
  no private libcamera checkout or running MORA is required.
- **Friendly to your compiler & CPU:** Standard GCC 13, 14, 15, and 16+ work
  out of the box (`GCC_VERSION=14` selects a specific installed major version if
  you ever want one), and `make` uses all CPU cores automatically (`make -j4 all`
  caps jobs; `make -j1 all` runs serially).
- **Clean when you mean it:** `make clean-apps` wipes compiled objects while
  keeping downloaded SDKs cached for fast offline rebuilds; `make clean` removes
  everything so the next `make all` starts fresh from the Internet.
- **Same code, simulated or airborne:** Simulation runs the real Sensoraia
  application code with simulated inputs; see the
  [simulation manual](examples/paparazzi/README.md) and
  [deployment guide](docs/README.md#deploy-to-mora) for the full tour.

## Customize A Module Or Contribute (Fork & Pull Request)

Every sensor module lives in its own directory under `modules/<module>/` with
its own `README.md` and `docs/` guide:

1. **Fork & clone:** Fork `sensoraia` on GitHub, then clone with submodules:
   `git clone --recurse-submodules https://github.com/<you>/sensoraia.git`.
2. **Tailor or add a module:** Edit an existing module under `modules/<name>/`
   (or add a new module folder with its `README.md`, `docs/`, and backend
   registration in `src/camera_backend_registry.c`), then verify your build
   with `make all` (`27 executables verified`, or including your new binary).
3. **Open a Pull Request:** Push a topic branch to your fork and open a Pull
   Request describing the module change and how you tested it in simulation or
   on MORA. See [Tailor Or Add A Module](docs/usher-camera-pipeline.md#tailor-or-add-a-module).

See [LICENSE](LICENSE) and the notices supplied with third-party components.
