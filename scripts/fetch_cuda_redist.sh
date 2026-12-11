#!/usr/bin/env bash
# Install a minimal, pinned CUDA toolkit (nvcc + cudart + CCCL headers) in user space, without sudo,
# from NVIDIA's redistributable archives. SHA-256 values are copied from NVIDIA's manifest
# https://developer.download.nvidia.com/compute/cuda/redist/redistrib_12.9.1.json and verified.
#
# Laptop (x86_64) only. On the Jetson, CUDA comes from JetPack and must not be replaced.
# CUDA 12.9.1 supports sm_120 (RTX 50xx) and runs on driver >= 575 (this laptop: 580.173).
set -euo pipefail

VERSION=12.9.1
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="${ROOT}/.toolchains/cuda-${VERSION}"
CACHE="${ROOT}/.toolchains/downloads"
BASE=https://developer.download.nvidia.com/compute/cuda/redist

if [[ "$(uname -m)" != "x86_64" ]]; then
  echo "This script is for the x86_64 development machine only (Jetson uses JetPack CUDA)." >&2
  exit 1
fi

# component  relative_path  sha256
COMPONENTS=(
  "cuda_nvcc/linux-x86_64/cuda_nvcc-linux-x86_64-12.9.86-archive.tar.xz 7a1a5b652e5ef85c82b721d10672fc9a2dbaab44e9bd3c65a69517bf53998c35"
  "cuda_cudart/linux-x86_64/cuda_cudart-linux-x86_64-12.9.79-archive.tar.xz 1f6ad42d4f530b24bfa35894ccf6b7209d2354f59101fd62ec4a6192a184ce99"
  "cuda_cccl/linux-x86_64/cuda_cccl-linux-x86_64-12.9.27-archive.tar.xz 8b1a5095669e94f2f9afd7715533314d418179e9452be61e2fde4c82a3e542aa"
)

if [[ -x "${DEST}/bin/nvcc" ]]; then
  echo "CUDA ${VERSION} already installed at ${DEST}"
  "${DEST}/bin/nvcc" --version | tail -1
  exit 0
fi

mkdir -p "${CACHE}" "${DEST}.partial"
for entry in "${COMPONENTS[@]}"; do
  read -r rel sha <<<"${entry}"
  file="${CACHE}/$(basename "${rel}")"
  if [[ ! -f "${file}" ]]; then
    echo "Downloading ${rel}"
    curl -fL --retry 3 -o "${file}.tmp" "${BASE}/${rel}"
    mv "${file}.tmp" "${file}"
  fi
  echo "${sha}  ${file}" | sha256sum --check --quiet
  # Each archive has a single top-level directory with bin/ include/ lib/ ... : merge them.
  tar -xJf "${file}" -C "${DEST}.partial" --strip-components=1
done
# CMake's FindCUDAToolkit and nvcc's profile expect lib64; the redistributables ship lib/.
if [[ -d "${DEST}.partial/lib" && ! -e "${DEST}.partial/lib64" ]]; then
  ln -s lib "${DEST}.partial/lib64"
fi
mv "${DEST}.partial" "${DEST}"
"${DEST}/bin/nvcc" --version | tail -2
echo "Configure with: -DHC_WITH_CUDA=ON -DCMAKE_CUDA_COMPILER=${DEST}/bin/nvcc"
