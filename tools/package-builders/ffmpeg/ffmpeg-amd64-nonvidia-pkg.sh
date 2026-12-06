#!/bin/bash
set -euo pipefail

# Set Working Directory
cd /tmp

# Install Variables
FFMPEG_VERSION="7.1.2"
SVT_AV1_VERSION="3.1.2"

echo "Building FFMPEG version ${FFMPEG_VERSION}."

# Delete Old Packages
rm -rf /tmp/pkg
rm -rf /tmp/ffmpeg

echo "Building FFMPEG VERSION ${FFMPEG_VERSION}."

# Install Dependencies
apt update
apt install -y \
    libaom-dev \
    libass-dev \
    libfdk-aac-dev \
    libdav1d-dev \
    libmp3lame-dev \
    libopus-dev \
    libvorbis-dev \
    libvpx-dev \
    libx264-dev \
    libx265-dev \
    libswscale-dev \
    liblzma-dev

# Delete Old Packages
rm -rf /tmp/pkg
rm -rf /tmp/ffmpeg

# Create Package Directory
mkdir -p /tmp/pkg/ffmpeg_${FFMPEG_VERSION}_amd64/usr/local
mkdir -p /tmp/pkg/ffmpeg_${FFMPEG_VERSION}_amd64/DEBIAN

# Create Control File
{
    echo "Package: ffmpeg-mrdt"
    echo "Version: ${FFMPEG_VERSION}"
    echo "Maintainer: ffmpeg"
    echo "Depends:"
    echo "Architecture: amd64"
    echo "Homepage: https://github.com/FFmpeg/FFmpeg"
    echo "Description: A prebuilt version of ffmpeg. Made by the Mars Rover Design Team."
} > /tmp/pkg/ffmpeg_${FFMPEG_VERSION}_amd64/DEBIAN/control

# This is a workaround for the libsvtav1-dev package not being available in the repository. The package is installed manually.
git clone --depth=1 --branch v${SVT_AV1_VERSION} https://gitlab.com/AOMediaCodec/SVT-AV1.git 
cd SVT-AV1
cd Build
# We need to install to system first. Then we can install to the package directory.
cmake .. -G"Unix Makefiles" -DCMAKE_BUILD_TYPE=Release
make -j 8
make install
cmake .. -G"Unix Makefiles" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local
make -j 8
make install DESTDIR=/tmp/pkg/ffmpeg_${FFMPEG_VERSION}_amd64
cd ../..
rm -rf SVT-AV1

# Download FFMPEG
git clone --recurse-submodules --depth 1 --branch n${FFMPEG_VERSION} https://github.com/FFmpeg/FFmpeg.git ffmpeg
cd ffmpeg

# Configure FFMPEG
./configure --prefix=/usr/local \
--disable-doc \
--enable-static \
--enable-shared \
--enable-pic \
--extra-libs="-lpthread -lm" \
--ld="g++" \
--enable-gpl \
--enable-libaom \
--enable-libass \
--enable-libfdk-aac \
--enable-libfreetype \
--enable-libmp3lame \
--enable-libopus \
--enable-libsvtav1 \
--enable-libdav1d \
--enable-libvorbis \
--enable-libvpx \
--enable-libx264 \
--enable-libx265 \
--enable-lzma \
--enable-nonfree \
--enable-pthreads 


# Install FFMPEG
make
make install DESTDIR=/tmp/pkg/ffmpeg_${FFMPEG_VERSION}_amd64

# Cleanup Install
cd ../
rm -rf ffmpeg

# Create Package
dpkg --build /tmp/pkg/ffmpeg_${FFMPEG_VERSION}_amd64

# Create Package Directory
mkdir -p /tmp/pkg/deb

# Copy Package
cp /tmp/pkg/ffmpeg_${FFMPEG_VERSION}_amd64.deb /tmp/pkg/deb/ffmpeg_${FFMPEG_VERSION}_amd64.deb

# Copy Package to NoNVIDIAFinal directory (temporary, appropriate action is to save the package to a repository)
echo "Copying package to NoNVIDIAFinal directory."
cp /tmp/pkg/deb/ffmpeg_${FFMPEG_VERSION}_amd64.deb /workspaces/Autonomy_Software/.devcontainer/NoNVIDIAFinal