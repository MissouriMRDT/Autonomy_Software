#!/bin/bash
set -euo pipefail

# Set Working Directory
cd /tmp

# Install Variables
GTEST_VERSION="1.17.0"


echo "Building google test version ${GTEST_VERSION}."

# Delete Old Packages
rm -rf /tmp/pkg
rm -rf /tmp/googletest

# Create Package Directory
mkdir -p /tmp/pkg/gtest_${GTEST_VERSION}_amd64/usr/local
mkdir -p /tmp/pkg/gtest_${GTEST_VERSION}_amd64/DEBIAN

# Create Control File
{
    echo "Package: googletest-mrdt"
    echo "Version: ${GTEST_VERSION}"
    echo "Maintainer: Google"
    echo "Depends:"
    echo "Architecture: amd64"
    echo "Homepage: https://google.github.io/googletest/"
    echo "Description: A prebuilt version of Google Test. Made by the Mars Rover Design Team."
} > /tmp/pkg/gtest_${GTEST_VERSION}_amd64/DEBIAN/control

# Download Google Test
git clone --depth 1 --branch v${GTEST_VERSION} https://github.com/google/googletest.git
mkdir googletest/build
cd googletest/build

# Build Google Test
cmake \
-D CMAKE_INSTALL_PREFIX=/tmp/pkg/gtest_${GTEST_VERSION}_amd64/usr/local ..

# Install Google Test
make
make install

# Cleanup Install
cd ../..
rm -rf googletest

# Create Package
dpkg --build /tmp/pkg/gtest_${GTEST_VERSION}_amd64

# Create Package Directory
mkdir -p /tmp/pkg/deb

# Copy Package
cp /tmp/pkg/gtest_${GTEST_VERSION}_amd64.deb /tmp/pkg/deb/gtest_${GTEST_VERSION}_amd64.deb

# Copy Package to NoNVIDIAFinal directory (temporary, appropriate action is to save the package to a repository)
echo "Copying package to NoNVIDIAFinal directory."
cp -v /tmp/pkg/deb/gtest_${GTEST_VERSION}_amd64.deb /workspaces/Autonomy_Software/.devcontainer/NoNVIDIAFinal/