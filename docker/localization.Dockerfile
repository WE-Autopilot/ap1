# Provide module sources and a stage for extra dependencies.
# Localization's dependencies (PCL, pcl_ros, the Autoware NDT and map loader
# packages) are all apt packages that rosdep installs from package.xml, so the
# dependencies stage adds nothing.


########################## source ##########################
FROM base AS source
WORKDIR ${AP1_WS}/src
COPY src/msgs msgs
COPY src/localization localization

####################### dependencies #######################
FROM base AS dependencies
