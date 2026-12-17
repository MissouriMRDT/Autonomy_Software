# Image Variables
ARG UBUNTU_MAJOR="22"

# Base Image (Bootstrap Image with packages)
FROM nvcr.io/nvidia/cuda:${CUDA_MAJOR}.${CUDA_MINOR}.${CUDA_PATCH}-cudnn-devel-ubuntu${UBUNTU_MAJOR}.04

# Install Variables
ARG UBUNTU_MAJOR="22"

# Set Timezone
ARG TZ="America/Chicago"
RUN echo "${TZ}" > /etc/localtime && \
    echo "${TZ}" > /etc/timezone

    # Set the default shell to bash with pipefail option. This ensures that the shell exits immediately if any command exits with a non-zero status.
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Set Timezone
RUN echo "${TZ}" > /etc/localtime && \
    echo "${TZ}" > /etc/timezone

# Set Working Directory
WORKDIR /opt

# Install DuckDB (amd64)
ARG DUCKDB_VERSION="1.5.2"
RUN wget -q https://github.com/duckdb/duckdb/releases/download/v${DUCKDB_VERSION}/libduckdb-linux-amd64.zip && \
    unzip libduckdb-linux-amd64.zip -d /tmp/duckdb && \
    cp /tmp/duckdb/libduckdb.so /usr/local/lib/ && \
    cp /tmp/duckdb/duckdb.hpp /usr/local/include/ && \
    cp /tmp/duckdb/duckdb.h /usr/local/include/ && \
    ldconfig && \
    rm -rf /tmp/duckdb libduckdb-linux-amd64.zip

# Install OpenCV
ARG OPENCV_VERSION="4.12.0"
RUN wget -q https://github.com/MissouriMRDT/Autonomy_Packages/raw/main/opencv/amd64/opencv_${OPENCV_VERSION}_amd64.deb && \
    dpkg -i opencv_${OPENCV_VERSION}_amd64.deb && \
    rm opencv_${OPENCV_VERSION}_amd64.deb

# Install PyTorch.
ARG TORCH_VERSION="2.8.0"
RUN wget -q https://github.com/MissouriMRDT/Autonomy_Packages/raw/main/pytorch/amd64/pytorch_${TORCH_VERSION}_amd64.deb && \
    dpkg -i pytorch_${TORCH_VERSION}_amd64.deb && \
    rm pytorch_${TORCH_VERSION}_amd64.deb

# Install FFMPEG
ARG FFMPEG_VERSION="7.1.2"
RUN wget -q https://github.com/MissouriMRDT/Autonomy_Packages/raw/main/ffmpeg/amd64/ffmpeg_${FFMPEG_VERSION}_amd64.deb && \
    dpkg -i ffmpeg_${FFMPEG_VERSION}_amd64.deb && \
    rm ffmpeg_${FFMPEG_VERSION}_amd64.deb

    # Install QT6
ARG QT6_VERSION="6.5.0"
RUN wget -q https://github.com/MissouriMRDT/Autonomy_Packages/raw/main/qt6/amd64/qt6_${QT6_VERSION}_amd64.deb && \
    dpkg -i qt6_${QT6_VERSION}_amd64.deb && \
    rm qt6_${QT6_VERSION}_amd64.deb

# Install VTK
ARG VTK_VERSION="9.5.1"
RUN wget -q https://github.com/MissouriMRDT/Autonomy_Packages/raw/main/vtk/amd64/vtk_${VTK_VERSION}_amd64.deb && \
    dpkg -i vtk_${VTK_VERSION}_amd64.deb && \
    rm vtk_${VTK_VERSION}_amd64.deb
    
# Install GeographicLib
ARG GEOLIB_VERSION="2.5.2"
RUN wget -q https://github.com/MissouriMRDT/Autonomy_Packages/raw/main/geolib/amd64/geolib_${GEOLIB_VERSION}_amd64.deb && \
    dpkg -i geolib_${GEOLIB_VERSION}_amd64.deb && \
    rm geolib_${GEOLIB_VERSION}_amd64.deb

# Install Libdatachannel
ARG LIBDATACHANNEL_VERSION="0.23.2"
RUN wget -q https://github.com/MissouriMRDT/Autonomy_Packages/raw/main/libdatachannel/amd64/libdatachannel_${LIBDATACHANNEL_VERSION}_amd64.deb && \
    dpkg -i libdatachannel_${LIBDATACHANNEL_VERSION}_amd64.deb && \
    rm libdatachannel_${LIBDATACHANNEL_VERSION}_amd64.deb

# Install PointCloudLibrary
ARG PCL_VERSION="1.15.1"
RUN wget -q https://github.com/MissouriMRDT/Autonomy_Packages/raw/main/pcl/amd64/pcl_${PCL_VERSION}_amd64.deb && \
    dpkg -i pcl_${PCL_VERSION}_amd64.deb && \
    rm pcl_${PCL_VERSION}_amd64.deb

# Install Quill
ARG QUILL_VERSION="10.1.0"
RUN wget -q https://github.com/MissouriMRDT/Autonomy_Packages/raw/main/quill/amd64/quill_${QUILL_VERSION}_amd64.deb && \
    dpkg -i quill_${QUILL_VERSION}_amd64.deb && \
    rm quill_${QUILL_VERSION}_amd64.deb

# Install Google Test
ARG GTEST_VERSION="1.17.0"
RUN wget -q https://github.com/MissouriMRDT/Autonomy_Packages/raw/main/gtest/amd64/gtest_${GTEST_VERSION}_amd64.deb && \
    dpkg -i gtest_${GTEST_VERSION}_amd64.deb && \
    rm gtest_${GTEST_VERSION}_amd64.deb

# Fix Perl Locale Error
RUN sed -i '/en_US.UTF-8/s/^# //g' /etc/locale.gen && locale-gen
ENV LANG=en_US.UTF-8
ENV LANGUAGE=en_US:en
ENV LC_ALL=en_US.UTF-8

# Enable Cowsay, Fortune, Lolcat, and other fun commands.
RUN mkdir -p ~/.config/fish/ && echo 'set fish_greeting; function random_message_or_donut; set rand (random 0 9999); if test $rand -eq 0; /workspaces/Autonomy_Software/data/Spinning_Donut/donut; else; set cowfile (ls /workspaces/Autonomy_Software/data/Cowsay_Cows/*.cow | shuf -n 1); /usr/games/fortune | /usr/games/cowsay -f $cowfile | /usr/games/lolcat -f; end; end; if status is-interactive; random_message_or_donut; end' >> ~/.config/fish/config.fish

# Set Fish as Default Shell.
RUN chsh -s /usr/bin/fish

# Set Labels
LABEL authors="Missouri S&T Mars Rover Design Team"
LABEL maintainer="Mars Rover Design Team <marsrover@mst.edu>"
LABEL org.opencontainers.image.source=https://github.com/missourimrdt/autonomy_software
LABEL org.opencontainers.image.licenses=GPL-3.0-only
LABEL org.opencontainers.image.version="v24.5.0"
LABEL org.opencontainers.image.description="Docker Image for Ubuntu ${UBUNTU_MAJOR}.04 with CUDA ${CUDA_MAJOR}.${CUDA_MINOR}, ZED SDK ${ZED_MAJOR}.${ZED_MINOR}, OpenCV ${OPENCV_VERSION}, Quill ${QUILL_VERSION}."
