#!/bin/bash
set -euo pipefail

# Set Working Directory
cd /tmp

# Install Variables
LIBDATACHANNEL_VERSION="0.23.2"

echo "Building libdatachannel version ${LIBDATACHANNEL_VERSION}."

# Delete Old Packages
rm -rf /tmp/pkg
rm -rf /tmp/libdatachannel

# Create Package Directory
mkdir -p /tmp/pkg/libdatachannel_${LIBDATACHANNEL_VERSION}_amd64/usr/local
mkdir -p /tmp/pkg/libdatachannel_${LIBDATACHANNEL_VERSION}_amd64/DEBIAN

# Create Control File
{
    echo "Package: libdatachannel-mrdt"
    echo "Version: ${LIBDATACHANNEL_VERSION}"
    echo "Maintainer: paullouisageneau"
    echo "Depends:"
    echo "Architecture: amd64"
    echo "Homepage: https://github.com/paullouisageneau/libdatachannel"
    echo "Description: A prebuilt version of libdatachannel for WebRTC and websocket connections. Made by the Mars Rover Design Team."
} > /tmp/pkg/libdatachannel_${LIBDATACHANNEL_VERSION}_amd64/DEBIAN/control

# Download LibDataChannel
git clone --recurse-submodules --depth 1 --branch v${LIBDATACHANNEL_VERSION} https://github.com/paullouisageneau/libdatachannel.git libdatachannel
mkdir libdatachannel/build
cd libdatachannel/build

# Build LibDataChannel
cmake \
-D CMAKE_INSTALL_PREFIX=/tmp/pkg/libdatachannel_${LIBDATACHANNEL_VERSION}_amd64/usr/local \
-D USE_GNUTLS=0 -D USE_NICE=0 \
-D BUILD_SHARED_LIBS=OFF \
-D CMAKE_BUILD_TYPE=Release ..

# Install LibDataChannel
make datachannel-static
make install datachannel-static

# Cleanup Install
cd ../..
rm -rf libdatachannel

# Create Package
dpkg --build /tmp/pkg/libdatachannel_${LIBDATACHANNEL_VERSION}_amd64

# Create Package Directory
mkdir -p /tmp/pkg/deb

# Copy Package
cp /tmp/pkg/libdatachannel_${LIBDATACHANNEL_VERSION}_amd64.deb /tmp/pkg/deb/libdatachannel_${LIBDATACHANNEL_VERSION}_amd64.deb

# Copy Package to NoNVIDIAFinal directory (temporary, appropriate action is to save the package to a repository)
echo "Copying package to NoNVIDIAFinal directory."
cp -v /tmp/pkg/deb/libdatachannel_${LIBDATACHANNEL_VERSION}_amd64.deb /workspaces/Autonomy_Software/.devcontainer/NoNVIDIAFinal/