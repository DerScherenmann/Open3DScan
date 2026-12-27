#!/bin/sh
cd "$(dirname "$0")" || exit 1
# Allow Vulkan to enumerate both cards on the hybrid Bazzite host.
# Only release the known legacy NVIDIA-only pin for this child process.
if [ "${OPEN3DSCAN_KEEP_ICD:-0}" != 1 ] && [ "${VK_DRIVER_FILES:-}" = /usr/share/vulkan/icd.d/nvidia_icd.x86_64.json ]; then
    unset VK_DRIVER_FILES
fi
exec ./scan-app --live "$@"
