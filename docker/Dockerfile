# syntax=docker/dockerfile:1.7
# Lean runtime image: ROS 2 Humble + CUDA + Alpamayo (1.5/Super + Edge) venvs.
# KIAPI Autoware and alpamayo-autoware sources are mounted at runtime (not baked in).
# Venvs live under /opt/alpamayo/venvs so host mounts do not hide them.
#
# Build (local alpamayo tree):
#   DOCKER_BUILDKIT=1 docker build -t kiapi/autoware-alpamayo:latest \
#     -f docker/Dockerfile \
#     --build-context alpamayo=/path/to/alpamayo-autoware \
#     docker/
#
# Build (remote clone via BuildKit git context):
#   DOCKER_BUILDKIT=1 docker build -t kiapi/autoware-alpamayo:latest \
#     -f docker/Dockerfile \
#     --build-context alpamayo=https://github.com/BottleXu/alpamayo-autoware.git \
#     docker/

ARG BASE_IMAGE=ghcr.io/autowarefoundation/autoware:universe-cuda-humble-2.1.1
FROM ${BASE_IMAGE}

ENV DEBIAN_FRONTEND=noninteractive \
    AUTOWARE_WS=/root/KIAPI_Planning_ws \
    ALPAMAYO_ROOT=/root/alpamayo-autoware \
    A1_5_VENV=/opt/alpamayo/venvs/a1_5_venv \
    A2E_VENV=/opt/alpamayo/venvs/a2e_venv \
    VENV=/opt/alpamayo/venvs/a1_5_venv \
    HF_HOME=/root/.cache/huggingface \
    QT_QPA_PLATFORMTHEME=qt5ct \
    PROJ_LIB=/usr/share/proj \
    PATH=/root/.local/bin:${PATH}

# Minimal extras for uv / venv bootstrap (base image already has ROS + CUDA).
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates \
      curl \
      git \
      python3-pip \
      python3-venv \
    && rm -rf /var/lib/apt/lists/*

# Install uv
RUN curl -LsSf https://astral.sh/uv/install.sh | sh \
    && uv --version

# Alpamayo sources from named build-context "alpamayo" (build-only; removed after venv create).
WORKDIR /opt/alpamayo
COPY --from=alpamayo . /opt/alpamayo/build/alpamayo-autoware

RUN rm -rf /opt/alpamayo/build/alpamayo-autoware/a1_5_venv \
      /opt/alpamayo/build/alpamayo-autoware/a2e_venv \
      /opt/alpamayo/build/alpamayo-autoware/build \
      /opt/alpamayo/build/alpamayo-autoware/install \
      /opt/alpamayo/build/alpamayo-autoware/log \
      /opt/alpamayo/build/alpamayo-autoware/.git \
      /opt/alpamayo/build/alpamayo-autoware/engines_trt \
      /opt/alpamayo/build/alpamayo-autoware/finetune \
      /opt/alpamayo/build/alpamayo-autoware/demo_recording \
    && find /opt/alpamayo/build -type d -name '__pycache__' -exec rm -rf {} + 2>/dev/null || true \
    && mkdir -p /opt/alpamayo/venvs

# Prebuilt FlashAttention wheel (Ampere/Hopper, cu12 + torch 2.8 + cxx11 ABI).
# Blackwell (sm_120) needs a source build; if this wheel fails, nodes still run with accel:=off.
ARG FLASH_ATTN_WHEEL=https://github.com/Dao-AILab/flash-attention/releases/download/v2.8.3/flash_attn-2.8.3%2Bcu12torch2.8cxx11abiTRUE-cp310-cp310-linux_x86_64.whl

WORKDIR /opt/alpamayo/build/alpamayo-autoware

# --- Alpamayo 1.5 / 2 Super venv (transformers 4.57) ---
# --no-install-project: runtime uses host-mounted sources via PYTHONPATH in run_*.sh
RUN uv venv /opt/alpamayo/venvs/a1_5_venv --python python3.10 \
    && . /opt/alpamayo/venvs/a1_5_venv/bin/activate \
    && uv sync --active --no-install-project --no-install-package flash-attn \
    && (uv pip install --python /opt/alpamayo/venvs/a1_5_venv/bin/python --no-deps "${FLASH_ATTN_WHEEL}" \
        || echo "WARNING: flash-attn wheel install failed; Super/1.5 will use sdpa/eager") \
    && uv pip install --python /opt/alpamayo/venvs/a1_5_venv/bin/python huggingface_hub \
    && /opt/alpamayo/venvs/a1_5_venv/bin/python -c "import torch; print('a1_5 torch', torch.__version__, 'cuda', torch.cuda.is_available())"

# --- Alpamayo 2 Edge venv (transformers 5.17; separate env) ---
RUN uv venv /opt/alpamayo/venvs/a2e_venv --python python3.10 \
    && uv pip install --python /opt/alpamayo/venvs/a2e_venv/bin/python -r requirements-alpamayo2-edge.txt \
    && (uv pip install --python /opt/alpamayo/venvs/a2e_venv/bin/python --no-deps "${FLASH_ATTN_WHEEL}" \
        || echo "WARNING: flash-attn wheel install failed; Edge can use accel:=off") \
    && uv pip install --python /opt/alpamayo/venvs/a2e_venv/bin/python huggingface_hub \
    && /opt/alpamayo/venvs/a2e_venv/bin/python -c "import torch; print('a2e torch', torch.__version__, 'cuda', torch.cuda.is_available())"

# Drop build-only sources; runtime mounts host alpamayo at ALPAMAYO_ROOT.
RUN rm -rf /opt/alpamayo/build

# Late apt layer (keeps alpamayo venv cache):
# - qt5ct: RViz dark theme (do not set QT_STYLE_OVERRIDE — it bypasses qt5ct palettes)
# - geopandas/shapely: kiapi_hdmap visualizer (package.xml exec_depend)
RUN apt-get update && apt-get install -y --no-install-recommends \
      qt5ct \
      python3-geopandas \
      python3-shapely \
      proj-data \
    && python3 -c "import geopandas, shapely; print('geopandas', geopandas.__version__, 'shapely', shapely.__version__)" \
    && rm -rf /var/lib/apt/lists/*

COPY qt5ct/qt5ct.conf /root/.config/qt5ct/qt5ct.conf
COPY qt5ct/rviz_dark.qss /root/.config/qt5ct/rviz_dark.qss

# CycloneDDS from humble/autoware:261208 (lo + docker0). Compose may remount the same file.
COPY autoware_cyclonedds/cyclonedds.xml /root/autoware_cyclonedds/cyclonedds.xml
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    CYCLONEDDS_URI=file:///root/autoware_cyclonedds/cyclonedds.xml

RUN mkdir -p /root/KIAPI_Planning_ws /root/alpamayo-autoware \
      /root/.cache/huggingface /root/models \
    && printf '%s\n' \
      'source /opt/ros/humble/setup.bash 2>/dev/null || true' \
      'if [ -f /opt/autoware/setup.bash ]; then source /opt/autoware/setup.bash; fi' \
      'if [ -f "${AUTOWARE_WS}/install/setup.bash" ]; then source "${AUTOWARE_WS}/install/setup.bash"; fi' \
      'unset QT_STYLE_OVERRIDE' \
      'export QT_QPA_PLATFORMTHEME="${QT_QPA_PLATFORMTHEME:-qt5ct}"' \
      'export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"' \
      'export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file:///root/autoware_cyclonedds/cyclonedds.xml}"' \
      '# Autoware DDS sysctl + lo multicast (needs --privileged / NET_ADMIN):' \
      '# https://autowarefoundation.github.io/autoware-documentation/main/installation/additional-settings-for-developers/network-configuration/dds-settings/' \
      'if [ "$(id -u)" = "0" ]; then' \
      '  ip link set lo multicast on 2>/dev/null || true' \
      '  if [ -w /proc/sys/net/core/rmem_max ]; then' \
      '    sysctl -q -w net.core.rmem_max=2147483647 \' \
      '      net.ipv4.ipfrag_time=3 \' \
      '      net.ipv4.ipfrag_high_thresh=134217728 2>/dev/null || true' \
      '    # Extra TX buffers (not in Autoware docs; helps dense LiDAR publish)' \
      '    sysctl -q -w net.core.rmem_default=16777216 \' \
      '      net.core.wmem_max=2147483647 net.core.wmem_default=16777216 2>/dev/null || true' \
      '  fi' \
      'fi' \
      'export ALPAMAYO_ROOT AUTOWARE_WS HF_HOME A1_5_VENV A2E_VENV VENV QT_QPA_PLATFORMTHEME RMW_IMPLEMENTATION CYCLONEDDS_URI' \
      'cd "${ALPAMAYO_ROOT}" 2>/dev/null || true' \
      > /root/.alpamayo_env.bash \
    && echo 'source /root/.alpamayo_env.bash' >> /root/.bashrc

WORKDIR /root
CMD ["/bin/bash"]
