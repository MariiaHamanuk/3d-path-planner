#!/usr/bin/env bash
set -e

SCRIPT=$(readlink -f "$0")
ROOT=$(dirname "$(dirname "$SCRIPT")")

# Container already running: open another shell in it instead of starting a second one
if [ -n "$(docker ps -q -f name=^3d-path-planner$)" ]; then
  exec docker exec -it 3d-path-planner bash
fi

# GPU detection: use the NVIDIA GPU only if it is actually usable, otherwise fall back to CPU
GPU_ARGS=()
if docker info 2>/dev/null | grep -qi "nvidia"; then
  # Linux with NVIDIA Container Toolkit installed
  GPU_ARGS=(--gpus all)
elif grep -qi microsoft /proc/version 2>/dev/null && command -v nvidia-smi >/dev/null && nvidia-smi >/dev/null 2>&1; then
  # WSL2 (Docker Desktop) with an NVIDIA Windows driver
  GPU_ARGS=(--gpus all)
fi

if [ ${#GPU_ARGS[@]} -gt 0 ]; then
  echo "NVIDIA GPU detected: enabling GPU rendering"
else
  echo "No usable NVIDIA GPU detected: using CPU rendering"
fi

# Opt-in, WSL2 only: OpenGL on the GPU. Enable with WSL_GPU_RENDERING=1 ./docker/run.sh, or
# `export WSL_GPU_RENDERING=1` in ~/.bashrc; without it nothing changes. --gpus gives the container
# CUDA only. OpenGL (Gazebo renders the drone's cameras with it) also needs the WSL GPU libraries
# and Mesa's d3d12 driver; without them Mesa falls back to llvmpipe, which renders on the CPU and
# slows the whole simulation down. WSL_GPU_ADAPTER picks the GPU on a machine with two (a laptop
# with integrated graphics); default NVIDIA.
WSL_GL_ARGS=()
if [ "${WSL_GPU_RENDERING:-0}" = "1" ]; then
  if grep -qi microsoft /proc/version 2>/dev/null && [ -e /usr/lib/wsl/lib/libd3d12.so ]; then
    WSL_GPU_ADAPTER="${WSL_GPU_ADAPTER:-NVIDIA}"
    WSL_GL_ARGS=(-v /usr/lib/wsl:/usr/lib/wsl:ro
                 -e LD_LIBRARY_PATH=/usr/lib/wsl/lib
                 -e GALLIUM_DRIVER=d3d12
                 -e MESA_D3D12_DEFAULT_ADAPTER_NAME="$WSL_GPU_ADAPTER")
    echo "WSL_GPU_RENDERING: OpenGL on the GPU through D3D12 (adapter: $WSL_GPU_ADAPTER)"
  else
    echo "WSL_GPU_RENDERING is set, but this is not WSL2 with GPU support (no /usr/lib/wsl/lib/libd3d12.so): OpenGL stays on the CPU"
  fi
fi

# Resource limits, so the simulation + mapping cannot starve the host.
# Override: DOCKER_CPUS=6 DOCKER_MEMORY=10g ./docker/run.sh   (applies when the container starts)
# Default: two thirds of the cores and 8 GB of RAM. Memory-swap equals memory: no swapping, so a
# runaway process is killed inside the container instead of freezing the host.
DOCKER_CPUS="${DOCKER_CPUS:-$(( ($(nproc) * 2 + 2) / 3 ))}"
DOCKER_MEMORY="${DOCKER_MEMORY:-8g}"
echo "Limits: $DOCKER_CPUS CPUs, $DOCKER_MEMORY RAM"

exec docker run -it --rm --init \
  --cpus="$DOCKER_CPUS" \
  --memory="$DOCKER_MEMORY" --memory-swap="$DOCKER_MEMORY" \
  "${GPU_ARGS[@]}" \
  "${WSL_GL_ARGS[@]}" \
  --name 3d-path-planner \
  --add-host=host.docker.internal:host-gateway \
  -p 8765:8765 \
  -v "$ROOT:/workspace" \
  -v "$(pwd)/docker/.tmux.conf:/root/.tmux.conf:ro" \
  3d-path-planner:dev bash