# Diplacam (`dipla_cam`)

Experimental native GP/diffusion eight-waypoint planner (`P1..P8`) for
rotorcraft adaptive sampling, running over USHER's shared camera-point UART
stream without optical photographs.

Start with the [Diplacam guide](docs/diplacam.md) for field configuration,
model descriptors, the Paparazzi Center rotorcraft simulation, and MORA
deployment.

## Build On Your PC

From the Sensoraia root:

```sh
make usher diplacam diplacam-arm64
bin/diplacam --help
```

## Select This Module

- **Paparazzi Center simulation:** Run `./kickstart.sh`, select aircraft
  `Bebop_DIPLACAM` (`nps` target), click **Build**, and execute session
  **Sensoraia Diplacam NPS**.
- **MORA deployment:** Set `CAMERA = diplacam` in `camera.conf` and run
  `make mora-deploy MORA_SSH_TARGET=air@theatre.local` for the full suite, or
  `make mora-deploy MORA_PROFILE=diplacam MORA_SSH_TARGET=air@theatre.local`
  for a fast Diplacam-only image (defaults to `diplacam-cyberzoo.ini`; pass
  `DIPLA_WORKER_CONFIG="$PWD/modules/dipla_cam/diplacam-example.ini"` for the
  100 m outdoor profile).
