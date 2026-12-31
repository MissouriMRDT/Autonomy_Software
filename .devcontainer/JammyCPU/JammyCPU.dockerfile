# Image Variables (Used to determine the base image ONLY)
ARG UBUNTU_MAJOR="22"

# Base Image
FROM ubuntu:${UBUNTU_MAJOR}.04

# Set Labels
LABEL authors="Missouri S&T Mars Rover Design Team"
LABEL maintainer="Mars Rover Design Team <marsrover@mst.edu>"
LABEL org.opencontainers.image.source=https://github.com/missourimrdt/autonomy_software
LABEL org.opencontainers.image.licenses=GPL-3.0-only
LABEL org.opencontainers.image.version="v24.5.0"
LABEL org.opencontainers.image.description="Docker Image for Ubuntu ${UBUNTU_MAJOR}.04 with no CUDA support"

ARG TZ="America/Chicago"
ARG CMAKE_VERSION="3.30.2"
ARG DUCKDB_VERSION="1.5.2"
#UBUNTU_MAJOR is re-declared here so it is accessible for setting the docker file label later. Without this line, it is only be accessible to the FROM command above
ARG UBUNTU_MAJOR="22"

# Set Non-Interactive Mode
ARG DEBIAN_FRONTEND=noninteractive

# Set the default shell to bash with pipefail option. This ensures that the shell exits immediately if any command exits with a non-zero status.
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Install Required Ubuntu Packages
#Update the package list
RUN apt-get update 

#REQUIRED PACKAGES: 
    #sudo - required to install packages
    #wget is needed to download duckDB
    #gcc-10 g++10 are necessary for building c++ code, gcovr is used for code coverage reports
    #build-essential - necessary for building packages from source
    #git - used for version configuration
    #pkg-config - used to manage library compile/link flags
    #locales - used for timezones
    #libgeographic-dev - used for working with UTM coordinates
    #libgtest-dev libgmock-dev provide google test functionality for software testing
    #libssl-dev is required for libdatachannel, which is used for some of the sim camera implementations
    #libeigen3-dev is assumed to be useful for linear algebra
    #python3-dev is required for some LIDAR functions, but using the python package manager (pip) is also the most convenient way to get Pytorch 
        #(The pip package includes some CUDA support out of the box as well as C++ support)
    #python3-pip is used to to get Pytorch specifically
    #python3-numpy is generally useful and is probably required for something
    #lib-opencv-dev is used for vision models in general
    #curl is used for the shell script to install c++
    #nlohmann-json3-dev is mentioned in CMake, it is assumed to be useful
    #unzip is needed when downloading DuckDB
    #libavdevice libavfilter libpostproc libsvtav1enc-dev are all listed as required packages for FFMPEG in CMakeLists

RUN apt-get update && apt-get install --no-install-recommends -y \
    sudo \
    wget \
    gcc-10 g++-10 gcovr \
    build-essential \
    git \
    pkg-config \
    locales \
    libgeographic-dev \
    libgtest-dev \
    libgmock-dev \
    libssl-dev \
    libeigen3-dev \
    python3-dev \
    python3-pip \
    python3-numpy \
    libopencv-dev \
    curl \
    nlohmann-json3-dev \
    gcovr \
    unzip \
    libavdevice-dev libavfilter-dev libpostproc-dev libsvtav1enc-dev
    
#Optional packages
    #ffmpeg is generally nice to have for video processing
    #bat is a cat clone with syntax highlighting and Git integration
    #bash-completion is generally nice to have for command line usage
    #fish is a user-friendly command line shell
    #git-lfs is used for large file storage in git repositories (which is useful for uploading Docker images or pre-compiled binaries to GitHub)
    #cowsay and lolcat are for fun

RUN apt-get update && apt-get install --no-install-recommends -y \
    ffmpeg \
    bat \
    bash-completion \
    fish \
    git-lfs \
    cowsay lolcat 

# Install CMake
#This script copies the file temporarily. The file is not included in the final Docker image
ARG CMAKE_VERSION="3.30.2"
RUN --mount=type=bind,source=install-cmake.sh,target=/tmp/install-cmake.sh \
    bash /tmp/install-cmake.sh ${CMAKE_VERSION};

#Use pip to install the CPU version of PyTorch (CUDA support is given by a different implementation)
RUN pip3 install torch torchvision --index-url https://download.pytorch.org/whl/cpu

#Build libdatachannel from source (required for some of the sim camera implementations). The command includes the 
#This is fast so it's included as part of the dockerfile instead of pulling a package from Github.
#This script copies the file temporarily. The file is not included in the final Docker image
RUN --mount=type=bind,source=libdatachannel-amd64-JammyCPU-pkg.sh,target=/tmp/libdatachannel-amd64-JammyCPU-pkg.sh \
    bash /tmp/libdatachannel-amd64-JammyCPU-pkg.sh

#Build quill from source (used for logging)
#This is fast so it's included as part of the dockerfile instead of pulling a package from Github
RUN --mount=type=bind,source=quill-amd64-JammyCPU-pkg.sh,target=/tmp/quill-amd64-JammyCPU-pkg.sh \
    bash /tmp/quill-amd64-JammyCPU-pkg.sh

#Set gcc, g++, and gcov version to default to version 10
RUN update-alternatives --install /usr/bin/gcc gcc /usr/bin/gcc-10 100 --slave /usr/bin/g++ \
    g++ /usr/bin/g++-10 --slave /usr/bin/gcov gcov /usr/bin/gcov-10

# Install DuckDB (amd64)
ARG DUCKDB_VERSION="1.5.2"
RUN wget -q https://github.com/duckdb/duckdb/releases/download/v${DUCKDB_VERSION}/libduckdb-linux-amd64.zip && \
    unzip libduckdb-linux-amd64.zip -d /tmp/duckdb && \
    cp /tmp/duckdb/libduckdb.so /usr/local/lib/ && \
    cp /tmp/duckdb/duckdb.hpp /usr/local/include/ && \
    cp /tmp/duckdb/duckdb.h /usr/local/include/ && \
    ldconfig && \
    rm -rf /tmp/duckdb libduckdb-linux-amd64.zip

# Set Timezone
RUN echo "${TZ}" > /etc/localtime && \
    echo "${TZ}" > /etc/timezone

# Fix Perl Locale Error
#I have no idea what this does - Grant Bergstrom
RUN sed -i '/en_US.UTF-8/s/^# //g' /etc/locale.gen && locale-gen
ENV LANG=en_US.UTF-8
ENV LANGUAGE=en_US:en
ENV LC_ALL=en_US.UTF-8

# Set Fish as Default Shell. This is assumed to be for user convienence, and is left at the end of the Docker file to not disturb anything else in here
RUN chsh -s /usr/bin/fish