# Lean Autoware + Alpamayo Docker

ROS 2 Humble + CUDA + Alpamayo (1.5 / Super / Edge) Python environments.  
**KIAPI Autoware is not baked into the image** — mount `KIAPI_Planning_ws` at runtime (same pattern as `ioniq5_autoware_alpamayo.bash`).

| | Size (approx.) |
|--|--|
| This image | ~25–35 GB (base ~15 GB + torch venvs) |
| Previous `humble/autoware:261208` | ~85 GB |

Model weights stay on the host (Hugging Face cache / `models`), not in the image.

## Requirements

- Docker + NVIDIA Container Toolkit (`--gpus all`)
- Host Autoware workspace with `install/` (this repo)
- GPU VRAM:
  - **Alpamayo 2 Edge**: 16 GB+ recommended (~6 GB peak)
  - **Alpamayo 1.5**: 24 GB+ recommended
  - **Alpamayo 2 Super**: 80 GB+ (peak ~69 GB)

## Build

```bash
cd /path/to/KIAPI_Planning_ws

# Local alpamayo-autoware tree (default path on KIAPI machines)
./docker/build.sh

# Or explicit local / remote context
ALPAMAYO_CONTEXT=/path/to/alpamayo-autoware ./docker/build.sh
ALPAMAYO_CONTEXT=https://github.com/BottleXu/alpamayo-autoware.git ./docker/build.sh
```

Equivalent manual command:

```bash
DOCKER_BUILDKIT=1 docker build -t kiapi/autoware-alpamayo:latest \
  -f docker/Dockerfile \
  --build-context alpamayo=/path/to/alpamayo-autoware \
  docker/
```

Image contents:

- Base: `ghcr.io/autowarefoundation/autoware:universe-cuda-humble-2.1.1`
- `/opt/alpamayo/alpamayo-autoware` — sources + `a1_5_venv` (1.5/Super) + `a2e_venv` (Edge)
- FlashAttention prebuilt wheel when available; otherwise use `accel:=off` / sdpa

## Run

```bash
# Defaults: KIAPI_WS = parent of docker/, HF_CACHE = ~/.cache/huggingface
./docker/docker-run.sh

# Other workstation
KIAPI_WS=/data/KIAPI_Planning_ws \
HF_CACHE=/data/huggingface \
MAP_DIR=/data/maps \
AUTOWARE_DATA=/data/autoware_data \
MODELS_DIR=/data/models \
./docker/docker-run.sh
```

Optional env vars for `docker-run.sh`:

| Variable | Default | Purpose |
|--|--|--|
| `IMAGE` | `kiapi/autoware-alpamayo:latest` | Image tag |
| `KIAPI_WS` | parent of `docker/` | Autoware workspace → `/root/KIAPI_Planning_ws` |
| `HF_CACHE` | `~/.cache/huggingface` | Model download cache |
| `MAP_DIR` | `~/autoware_resource/map` | Maps (if present) |
| `AUTOWARE_DATA` | `~/autoware_data` | Perception artifacts (if present) |
| `MODELS_DIR` | `~/autoware_resource/latest/git/models` | Extra models (if present) |
| `MOUNT_ALPAMAYO_SRC` | `0` | `1` = overlay host alpamayo sources (hides image venvs) |

## Inside the container

```bash
source /root/KIAPI_Planning_ws/install/setup.bash
cd "$ALPAMAYO_ROOT"

# Alpamayo 2 Edge
VENV=a2e_venv ./run_alpamayo2_edge_node.sh \
  -p lanelet2_map_path:=/root/autoware_resource/map/<map>/lanelet2_map.osm

# Alpamayo 1.5 / 2 Super (uses a1_5_venv by default)
./run_alpamayo2_node.sh
```

HF login (gated 1.5 / Super weights):

```bash
source a1_5_venv/bin/activate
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
3. Copy HF cache / maps / `autoware_data` as needed
4. Run `./docker/docker-run.sh` with paths set via env vars
