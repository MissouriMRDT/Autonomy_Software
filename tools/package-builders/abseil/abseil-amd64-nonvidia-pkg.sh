#!/bin/bash
set -euo pipefail

# Set Working Directory
cd /tmp

# Install Variables
ABSEIL_VERSION="20250814.0"


echo "Building ABSEIL version ${ABSEIL_VERSION}."
# Delete Old Packages (or old folders used to build the package)
rm -rf /tmp/pkg
rm -rf /tmp/abseil

# Create Package Directory
mkdir -p /tmp/pkg/abseil_${ABSEIL_VERSION}_amd64/usr/local
mkdir -p /tmp/pkg/abseil_${ABSEIL_VERSION}_amd64/DEBIAN

# Create Control File
{
    echo "Package: abseil-mrdt"
    echo "Version: ${ABSEIL_VERSION}"
    echo "Maintainer: abseil"
    echo "Depends:"
    echo "Architecture: amd64"
    echo "Homepage: https://abseil.io/docs/cpp/guides/"
    echo "Description: A prebuilt version of Abseil. Made by the Mars Rover Design Team."
} > /tmp/pkg/abseil_${ABSEIL_VERSION}_amd64/DEBIAN/control

# Download Abseil
rm -rf /tmp/abseil-cpp #Remove the directory to clone to if it already exists for some reason, it should really be deleted later
git clone --depth 1 --branch ${ABSEIL_VERSION} https://github.com/abseil/abseil-cpp.git
mkdir -p abseil-cpp/build && cd abseil-cpp/build

# Build Abseil
cmake \
-D CMAKE_INSTALL_PREFIX=/tmp/pkg/abseil_${ABSEIL_VERSION}_amd64/usr/local \
-D CMAKE_BUILD_TYPE=Release \
-D CMAKE_CXX_STANDARD=20 \
-D ABSL_ENABLE_INSTALL=ON ..

# Install Abseil
make
make install
mkdir -p /tmp/pkg/abseil_${ABSEIL_VERSION}_amd64/usr/lib
cp -r /tmp/pkg/abseil_${ABSEIL_VERSION}_amd64/usr/local/lib/libabsl* /tmp/pkg/abseil_${ABSEIL_VERSION}_amd64/usr/lib/

# Cleanup Install
cd ../..
rm -rf abseil-cpp

# Create Package
dpkg --build /tmp/pkg/abseil_${ABSEIL_VERSION}_amd64

# Create Package Directory
mkdir -p /tmp/pkg/deb

# Copy Package
cp /tmp/pkg/abseil_${ABSEIL_VERSION}_amd64.deb /tmp/pkg/deb/abseil_${ABSEIL_VERSION}_amd64.deb

# Copy Package to NoNVIDIAFinal directory (temporary, appropriate action is to save the package to a repository)
echo "Copying package to NoNVIDIAFinal directory (temporary)."
cp /tmp/pkg/deb/abseil_${ABSEIL_VERSION}_amd64.deb /workspaces/Autonomy_Software/.devcontainer/NoNVIDIAFinal