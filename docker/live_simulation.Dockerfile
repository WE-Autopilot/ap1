# Live CARLA simulation module: standalone ROS 2 sensor bridge (camera + LiDAR + /tf_static).
#
# Built into its own image (never included in perception/control/all deploy or
# dev images) so CARLA stays isolated from the car's runtime stack, modelled on
# WATonomous's simulation module.

########################## source ##########################
FROM base AS source
WORKDIR ${AP1_WS}/src
COPY src/live_simulation live_simulation

####################### dependencies #######################
# carla==0.9.16 only ships linux/amd64 wheels and has no rosdep key.
# --no-deps prevents pip from replacing apt's numpy.
FROM base AS dependencies
ARG CARLA_VERSION=0.9.16
RUN pip install --no-cache-dir --no-deps "carla==${CARLA_VERSION}"
