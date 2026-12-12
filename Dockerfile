# Builds the core library and both ROS packages at the pinned versions;
# running the image runs every test.
#
#   docker build -t torque-aware-trajectory .
#   docker run --rm torque-aware-trajectory
#
# No GUI: the RViz demo is not supported in here. The image carries only
# what building and testing need; docs/reproducing.md says how to run
# the demo.
#
# The base image is pinned by digest, and the four libraries the
# alignment depends on are pinned and then checked by
# ci/install_deps.sh. Fully qualified, so that Podman builds it without
# asking which registry "ros" means.
FROM docker.io/library/ros:jazzy@sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c

WORKDIR /ws/torque_aware_trajectory

# Dependencies first, on their own layer: they change far less often
# than the source.
COPY ci/install_deps.sh ci/versions.env ci/
RUN bash ci/install_deps.sh && rm -rf /var/lib/apt/lists/*

COPY . .
RUN bash ci/build.sh

CMD ["bash", "ci/test.sh"]
