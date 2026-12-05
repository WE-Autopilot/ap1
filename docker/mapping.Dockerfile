# Mapping module: ap1_mapping (map generation, CARLA recording) and LIO-SAM.
# Also present as an intermediary for dependency management in build stages.
#
# LIO-SAM is built here, in dependencies, instead of in /ws/src: it isn't a
# rosdep key (never released), and building it once in the image means dev
# containers have it ready, with nothing to clone, patch or build. It goes into
# /opt/ap1, which ap1_env.sh sources in every container and which the deploy
# image keeps. The pinned commit is WE-Autopilot's fork: upstream's ros2 branch
# plus the Jazzy patches (Eigen3, cv_bridge, lio_sam_lidar frame).

########################## source ##########################
FROM base AS source
WORKDIR ${AP1_WS}/src
# ap1_msgs: the message package every module shares
COPY src/msgs msgs
COPY src/mapping mapping

####################### dependencies #######################
# Dependencies rosdep can't express go here. Use it as a last resort: anything
# declared in src/mapping/package.xml is installed by base.Dockerfile.
FROM base AS dependencies
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG LIO_SAM_REF=a940dcea86563331292c3d813c170a7d3196c650
ADD https://github.com/WE-Autopilot/LIO-SAM.git#${LIO_SAM_REF} /tmp/lio_ws/src/LIO-SAM
# LIO-SAM's own dependencies (GTSAM, PCL, OpenCV...), then LIO-SAM into /opt/ap1.
# Its files take 1-2 GB per compiler process: one package, two jobs, so the
# build fits in Docker Desktop's default 8 GB.
RUN apt-get update && \
    rosdep install --from-paths /tmp/lio_ws/src --ignore-src -y --rosdistro "${ROS_DISTRO}" && \
    source "/opt/ros/${ROS_DISTRO}/setup.bash" && \
    cd /tmp/lio_ws && \
    MAKEFLAGS=-j2 colcon build \
      --merge-install \
      --install-base "${AP1_INSTALL}" \
      --executor sequential \
      --event-handlers console_direct- \
      --cmake-args \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTING=OFF \
        -DPython3_EXECUTABLE=/usr/bin/python3 && \
    rm -rf /tmp/lio_ws /var/lib/apt/lists/*
# The CARLA client (record_bag, map_carla), only in the CARLA image (bake target
# mapping-carla-dev sets AP1_CARLA=1 and builds for linux/amd64, since the client
# only has x86_64 wheels). An explicit switch, so mapping:cpu-dev has the same
# contents on every build machine. --no-deps keeps pip from replacing apt's numpy.
ARG AP1_CARLA=0
RUN if [ "${AP1_CARLA}" = "1" ]; then \
      pip install --no-cache-dir --no-deps carla==0.9.16; \
    fi
# Where map_bag and record_bag look for bags and write maps; compose mounts the
# repo's bags/ and maps/ there
ENV AP1_BAGS=${AP1_WS}/bags \
    AP1_MAPS=${AP1_WS}/maps
