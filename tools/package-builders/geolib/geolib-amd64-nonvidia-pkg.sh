#!/bin/bash
set -euo pipefail

# Set Working Directory
cd /tmp

# Install Variables
GEOLIB_VERSION="2.5.2"

echo "Building GeographicLib version ${GEOLIB_VERSION}."

# Delete Old Packages
rm -rf /tmp/pkg
rm -rf /tmp/geographiclib

# Create Package Directory
mkdir -p /tmp/pkg/geolib_${GEOLIB_VERSION}_amd64/usr/local
mkdir -p /tmp/pkg/geolib_${GEOLIB_VERSION}_amd64/DEBIAN

# Create Control File
{
    echo "Package: geographiclib-mrdt"
    echo "Version: ${GEOLIB_VERSION}"
    echo "Maintainer: GeographicLib"
    echo "Depends:"
    echo "Architecture: amd64"
    echo "Homepage: https://geographiclib.sourceforge.io/"
    echo "Description: A prebuilt version of GeographicLib. Made by the Mars Rover Design Team."
} > /tmp/pkg/geolib_${GEOLIB_VERSION}_amd64/DEBIAN/control

# Download GeographicLib
git clone --depth 1 --branch v${GEOLIB_VERSION} https://github.com/geographiclib/geographiclib.git
mkdir geographiclib/build
cd geographiclib/build

# Build GeographicLib
cmake \
-D CMAKE_INSTALL_PREFIX=/tmp/pkg/geolib_${GEOLIB_VERSION}_amd64/usr/local \
-D CMAKE_BUILD_TYPE=Release ..

# Install GeographicLib
make
make install

# Cleanup Install
cd ../..
rm -rf geographiclib

# Create Package
dpkg --build /tmp/pkg/geolib_${GEOLIB_VERSION}_amd64

# Create Package Directory
mkdir -p /tmp/pkg/deb

# Copy Package
cp /tmp/pkg/geolib_${GEOLIB_VERSION}_amd64.deb /tmp/pkg/deb/geolib_${GEOLIB_VERSION}_amd64.deb

# Copy Package to NoNVIDIAFinal directory (temporary, appropriate action is to save the package to a repository)
echo "Copying package to NoNVIDIAFinal directory."
cp /tmp/pkg/deb/geolib_${GEOLIB_VERSION}_amd64.deb /workspaces/Autonomy_Software/.devcontainer/NoNVIDIAFinal/