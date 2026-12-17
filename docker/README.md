# Lean Autoware + Alpamayo Docker

ROS 2 Humble + CUDA + Alpamayo (1.5 / Super / Edge) Python environments.  
**KIAPI Autoware and alpamayo-autoware sources are not baked into the image** — mount both at runtime. Venvs live under `/opt/alpamayo/venvs` so mounts do not hide them.

| | Size (approx.) |
|--|--|
| This image | ~25–40 GB (base ~15 GB + torch venvs) |
| Previous `humble/autoware:261208` | ~85 GB |

Model weights stay on the host (Hugging Face cache / `models`), not in the image.

## Requirements

- Docker + NVIDIA Container Toolkit (`--gpus all`)
- Host Autoware workspace with `install/` (this repo)
- Host [alpamayo-autoware](https://github.com/BottleXu/alpamayo-autoware) checkout
- GPU VRAM:
  - **Alpamayo 2 Edge**: 16 GB+ recommended (~6 GB peak)
  - **Alpamayo 1.5**: 24 GB+ recommended
  - **Alpamayo 2 Super**: 80 GB+ (peak ~69 GB)

## Build

```bash
cd /path/to/KIAPI_Planning_ws

# Local alpamayo-autoware tree (used only to install venv deps into the image)
./docker/build.sh

# Or explicit local / remote context
ALPAMAYO_CONTEXT=/path/to/alpamayo-autoware ./docker/build.sh
ALPAMAYO_CONTEXT=https://github.com/BottleXu/alpamayo-autoware.git ./docker/build.sh
```

Image contents:

- Base: `ghcr.io/autowarefoundation/autoware:universe-cuda-humble-2.1.1`
- `/opt/alpamayo/venvs/a1_5_venv` — 1.5 / Super
- `/opt/alpamayo/venvs/a2e_venv` — Edge
- FlashAttention prebuilt wheel when available; otherwise use `accel:=off` / sdpa
- `qt5ct` + dark palette (`QT_QPA_PLATFORMTHEME=qt5ct`; do not set `QT_STYLE_OVERRIDE`)
- Fallback QSS: `rviz2 --stylesheet /root/.config/qt5ct/rviz_dark.qss`
- `python3-geopandas` / `python3-shapely` for `kiapi_hdmap`
- CycloneDDS: `docker/autoware_cyclonedds/cyclonedds.xml`; `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`
- Autoware DDS sysctl on start (`rmem_max`, `ipfrag_time`, `ipfrag_high_thresh`, `lo` multicast) + TX `wmem_*`

## Run (Compose)

```bash
# Defaults: KIAPI_WS = parent of docker/, ALPAMAYO_HOST_DIR = ~/.../alpamayo-autoware
./docker/docker-run.sh

# Local dev (+ Cursor plans mount)
./docker/local_dev_run.sh

# Other workstation — env vars or copy docker/.env.example → docker/.env
KIAPI_WS=/data/KIAPI_Planning_ws \
ALPAMAYO_HOST_DIR=/data/alpamayo-autoware \
HF_CACHE=/data/huggingface \
MAP_DIR=/data/maps \
AUTOWARE_DATA=/data/autoware_data \
./docker/docker-run.sh

# Direct compose (from docker/)
cd docker
./prepare-x11.sh
docker compose run --rm autoware
```

Optional env vars (also in `.env.example`):

| Variable | Default | Purpose |
|--|--|--|
| `IMAGE` | `kiapi/autoware-alpamayo:latest` | Image tag |
| `KIAPI_WS` | parent of `docker/` | Autoware → `/root/KIAPI_Planning_ws` |
| `ALPAMAYO_HOST_DIR` | `~/autoware_resource/latest/git/alpamayo-autoware` | Alpamayo → `/root/alpamayo-autoware` |
| `HF_CACHE` | `~/.cache/huggingface` | Model download cache |
| `MAP_DIR` | `~/autoware_resource/map` | Maps |
| `AUTOWARE_DATA` | `~/autoware_data` | Perception artifacts |
| `MODELS_DIR` | `~/autoware_resource/latest/git/models` | Extra models |

## Inside the container

```bash
source /root/KIAPI_Planning_ws/install/setup.bash
cd "$ALPAMAYO_ROOT"

# Alpamayo 2 Edge (image venv)
VENV=$A2E_VENV ./run_alpamayo2_edge_node.sh \
  -p lanelet2_map_path:=/root/autoware_resource/map/<map>/lanelet2_map.osm

# Alpamayo 1.5 / 2 Super (default VENV=$A1_5_VENV)
./run_alpamayo2_node.sh
```

HF login (gated 1.5 / Super weights):

```bash
source "$A1_5_VENV/bin/activate"
huggingface-cli login
```

## Rebuild note

If `KIAPI_Planning_ws/install` was built under `humble/autoware:261208` (or another image) and binaries fail to load here, rebuild once inside this container:

```bash
cd /root/KIAPI_Planning_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

## Porting to another workstation

1. `docker save kiapi/autoware-alpamayo:latest | gzip > alpamayo.tar.gz` (or rebuild from this `docker/`)
2. Copy / clone `KIAPI_Planning_ws` (with `install/` or rebuild)
3. Clone `alpamayo-autoware` on the host
4. Copy HF cache / maps / `autoware_data` as needed
5. Copy `docker/.env.example` → `docker/.env` (set `KIAPI_WS` + `ALPAMAYO_HOST_DIR`) and run `./docker/docker-run.sh`
