# Build on the PC5 (aarch64). See README.md for creating the four payloads.
# No downloads or dependency resolution during build, apart from the base pull.
ARG BASE_IMAGE=nvcr.io/nvidia/l4t-jetpack:r35.3.1
FROM ${BASE_IMAGE}

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
LABEL org.opencontainers.image.title="H1-2 PC5 FoundationPose and SAM2" \
      h1.l4t="35.3.1" h1.python="3.12" h1.pytorch="2.5.1" h1.cuda="12.2" \
      h1.foundationpose.engine="torch"

# Restore the same absolute prefixes as the ARM build, including native ROS
# message libraries and installed GPU extensions. Never copy x86 wheels here.
ADD runtime-env.tar.gz /
ADD cuda122.tar.gz /
ADD tracker-workspace.tar.gz /
ADD model-weights.tar.gz /home/unitree/.cache/pose-tracker-core/objects/weights/
COPY payload-manifest.json /opt/h1-container/payload-manifest.json
COPY entrypoint.sh check.py /opt/h1-container/

ENV HOME=/home/unitree \
    CONDA_PREFIX=/home/unitree/miniforge3/envs/pose_tracker \
    CUDA_HOME=/usr/local/cuda-12.2 \
    CUDA_PATH=/usr/local/cuda-12.2 \
    PATH=/home/unitree/miniforge3/envs/pose_tracker/bin:/usr/local/cuda-12.2/bin:${PATH} \
    PYTHONPATH=/home/unitree/pose_tracker_ros2/core/src \
    POSE_TRACKER_CACHE=/home/unitree/.cache/pose-tracker-core \
    POSE_TRACKER_SAM2_COMPILED=0 \
    TORCH_CUDA_ARCH_LIST=8.7 \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics \
    ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    H1_DDS_INTERFACE=eth10

RUN mkdir -p "$POSE_TRACKER_CACHE" \
    && chown -R 1000:1000 /home/unitree/.cache \
    && chmod 755 /opt/h1-container/entrypoint.sh \
    && /opt/h1-container/entrypoint.sh check --imports

WORKDIR /home/unitree/pose_tracker_ros2
ENTRYPOINT ["/opt/h1-container/entrypoint.sh"]
CMD ["tracker"]
