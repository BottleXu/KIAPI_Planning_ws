# syntax=docker/dockerfile:1.7
# Lean runtime image: ROS 2 Humble + CUDA + Alpamayo (1.5/Super + Edge) venvs.
# Autoware KIAPI workspace is mounted at runtime (not baked in).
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
    ALPAMAYO_ROOT=/opt/alpamayo/alpamayo-autoware \
    HF_HOME=/root/.cache/huggingface \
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

# Alpamayo sources from named build-context "alpamayo" (local path or git URL).
WORKDIR /opt/alpamayo
COPY --from=alpamayo . /opt/alpamayo/alpamayo-autoware

# Drop host build artifacts / venvs that must not enter the image.
WORKDIR /opt/alpamayo/alpamayo-autoware
RUN rm -rf a1_5_venv a2e_venv build install log \
      .git engines_trt finetune demo_recording \
      __pycache__ .pytest_cache .ruff_cache \
    && find . -type d -name '__pycache__' -exec rm -rf {} + 2>/dev/null || true

# Prebuilt FlashAttention wheel (Ampere/Hopper, cu12 + torch 2.8 + cxx11 ABI).
# Blackwell (sm_120) needs a source build; if this wheel fails, nodes still run with accel:=off.
ARG FLASH_ATTN_WHEEL=https://github.com/Dao-AILab/flash-attention/releases/download/v2.8.3/flash_attn-2.8.3%2Bcu12torch2.8cxx11abiTRUE-cp310-cp310-linux_x86_64.whl

# --- Alpamayo 1.5 / 2 Super venv (transformers 4.57) ---
RUN uv venv a1_5_venv --python python3.10 \
    && . a1_5_venv/bin/activate \
    && uv sync --active --no-install-package flash-attn \
    && (uv pip install --python a1_5_venv/bin/python --no-deps "${FLASH_ATTN_WHEEL}" \
        || echo "WARNING: flash-attn wheel install failed; Super/1.5 will use sdpa/eager") \
    && uv pip install --python a1_5_venv/bin/python huggingface_hub \
    && a1_5_venv/bin/python -c "import torch; print('a1_5 torch', torch.__version__, 'cuda', torch.cuda.is_available())"

# --- Alpamayo 2 Edge venv (transformers 5.17; separate env) ---
RUN uv venv a2e_venv --python python3.10 \
    && uv pip install --python a2e_venv/bin/python -r requirements-alpamayo2-edge.txt \
    && (uv pip install --python a2e_venv/bin/python --no-deps "${FLASH_ATTN_WHEEL}" \
        || echo "WARNING: flash-attn wheel install failed; Edge can use accel:=off") \
    && uv pip install --python a2e_venv/bin/python huggingface_hub \
    && a2e_venv/bin/python -c "import torch; print('a2e torch', torch.__version__, 'cuda', torch.cuda.is_available())"

# Convenience: default Autoware workspace path used by alpamayo run_*.sh
ENV VENV=${ALPAMAYO_ROOT}/a1_5_venv

RUN mkdir -p /root/KIAPI_Planning_ws /root/.cache/huggingface /root/models \
    && printf '%s\n' \
      'source /opt/ros/humble/setup.bash 2>/dev/null || true' \
      'if [ -f /opt/autoware/setup.bash ]; then source /opt/autoware/setup.bash; fi' \
      'if [ -f "${AUTOWARE_WS}/install/setup.bash" ]; then source "${AUTOWARE_WS}/install/setup.bash"; fi' \
      'export ALPAMAYO_ROOT AUTOWARE_WS HF_HOME' \
      'cd "${ALPAMAYO_ROOT}" 2>/dev/null || true' \
      > /root/.alpamayo_env.bash \
    && echo 'source /root/.alpamayo_env.bash' >> /root/.bashrc

WORKDIR /root
CMD ["/bin/bash"]
