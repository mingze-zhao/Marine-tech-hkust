FROM osrf/ros:noetic-desktop-full@sha256:7dbfb9576d8e6d226c31e06129a82aaab8702695f38eca2116918cb9b9308797
ENV DEBIAN_FRONTEND=noninteractive DISABLE_ROS1_EOL_WARNINGS=1
RUN apt-get -o Dir::Etc::sourceparts=- -o Acquire::Retries=2 update && \
    apt-get -o Dir::Etc::sourceparts=- install -y --no-install-recommends xvfb xauth && \
    rm -rf /var/lib/apt/lists/*
