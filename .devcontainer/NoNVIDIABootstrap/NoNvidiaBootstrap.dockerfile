# Image Variables (Used to determine the base image ONLY)
ARG UBUNTU_MAJOR="22"

# Base Image
FROM ubuntu:${UBUNTU_MAJOR}.04

ARG TZ="America/Chicago"
ARG CMAKE_VERSION="3.30.2"
#UBUNTU_MAJOR is re-declared here so it is accessible for setting the docker file label later
ARG UBUNTU_MAJOR


# Set Non-Interactive Mode
ARG DEBIAN_FRONTEND=noninteractive

# Set the default shell to bash with pipefail option. This ensures that the shell exits immediately if any command exits with a non-zero status.
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Install Required Ubuntu Packages
RUN apt-get update && apt-get install --no-install-recommends -y iputils-ping \
    build-essential lld gdb less udev zstd sudo libgomp1 python-is-python3 \
    cmake git libgtk2.0-dev pkg-config libx264-dev libdrm-dev ssh wget \
    libtbb2 libtbb-dev libjpeg-dev libpng-dev libtiff-dev tzdata net-tools \
    yasm libatlas-base-dev libpq-dev libpostproc-dev libusb-1.0-0-dev \
    libxine2-dev libglew-dev libtiff5-dev zlib1g-dev cowsay lolcat locales usbutils \
    libeigen3-dev python3-dev python3-pip python3-numpy libx11-dev xauth libssl-dev \
    valgrind doxygen graphviz htop nano fortune fortunes \
    vim-common nlohmann-json3-dev gcovr lcov curl unzip \
    libaom-dev libass-dev libfdk-aac-dev libdav1d-dev libmp3lame-dev \
    libopus-dev libvorbis-dev libvpx-dev libx265-dev \
    libboost-all-dev libflann-dev libqhull-dev libopenni-dev libopenni2-dev \
    libsvm-dev libxerces-c-dev libhdf5-dev \
    libcjson-dev libpcap-dev sqlite3 libsqlite3-dev \
    libswscale-dev liblzma-dev libsvtav1-dev

# Nice to have
RUN apt-get update && apt-get install --no-install-recommends -y bat \
    bash-completion fish git-lfs

# Remove Unused Packages.
RUN apt-get purge 'qt5-*' 'libqt5*' && apt-get autoremove --purge -y

# Install Required Python Packages and link python3 executable to python.
RUN python -m pip install numpy opencv-python pyopengl matplotlib

# Set Timezone
RUN echo "${TZ}" > /etc/localtime && \
    echo "${TZ}" > /etc/timezone

# Install gcc/g++
RUN apt-get install  --no-install-recommends -y \
    gcc-10 g++-10 && \
    rm -rf /var/lib/apt/lists/* && \
    update-alternatives --install /usr/bin/gcc gcc /usr/bin/gcc-10 100 --slave /usr/bin/g++ \
    g++ /usr/bin/g++-10 --slave /usr/bin/gcov gcov /usr/bin/gcov-10

# Install CMake
#COPY install-cmake.sh /tmp/
#RUN if [ "${CMAKE_VERSION}" != "none" ]; then \
#    chmod +x /tmp/install-cmake.sh && /tmp/install-cmake.sh ${CMAKE_VERSION}; \
#    fi && \
#    rm -f /tmp/install-cmake.sh

# Fix Perl Locale Error
RUN sed -i '/en_US.UTF-8/s/^# //g' /etc/locale.gen && locale-gen
ENV LANG=en_US.UTF-8
ENV LANGUAGE=en_US:en
ENV LC_ALL=en_US.UTF-8

# Set Fish as Default Shell.
RUN chsh -s /usr/bin/fish

# Set Labels
LABEL authors="Missouri S&T Mars Rover Design Team"
LABEL maintainer="Mars Rover Design Team <marsrover@mst.edu>"
LABEL org.opencontainers.image.source=https://github.com/missourimrdt/autonomy_software
LABEL org.opencontainers.image.licenses=GPL-3.0-only
LABEL org.opencontainers.image.version="v24.5.0"
LABEL org.opencontainers.image.description="Bootstrap Docker Image for Ubuntu ${UBUNTU_MAJOR}.04 with no CUDA support"
