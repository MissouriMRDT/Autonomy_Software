#!/bin/bash
set -euo pipefail

# Set Working Directory
cd /tmp

# Install Variables
QT6_VERSION="6.5.0"

echo "Package version ${QT6_VERSION} does not exist in the repository. Building the package."

# Delete Old Packages
rm -rf /tmp/pkg
rm -rf /tmp/qt6

# Create Package Directory
mkdir -p /tmp/pkg/qt6_${QT6_VERSION}_amd64/usr/local
mkdir -p /tmp/pkg/qt6_${QT6_VERSION}_amd64/DEBIAN

# Create Control File
{
    echo "Package: qt6-mrdt"
    echo "Version: ${QT6_VERSION}"
    echo "Maintainer: Qt Project"
    echo "Depends:"
    echo "Architecture: amd64"
    echo "Homepage: https://www.qt.io/"
    echo "Description: A built version of Qt6 Base Module with Qt Quick."
} > /tmp/pkg/qt6_${QT6_VERSION}_amd64/DEBIAN/control

# Install prerequisites for building qt6
sudo apt update
sudo apt install -y build-essential cmake ninja-build git

# Clone qtbase repository from Qt Project
git clone --depth 1 --branch v${QT6_VERSION} https://code.qt.io/qt/qtbase.git qt6
cd qt6

# Create build directory for qt6 base
mkdir build && cd build

# Configure via cmake (using Ninja)
cmake -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=/tmp/pkg/qt6_${QT6_VERSION}_amd64/usr/local \
    ..

echo "Before qt6 base build"

# Build and install qt6 base
ninja
ninja install

echo "After qt6 base build, before temp directory cleanup"

# Cleanup sources after install of qt6 base
cd /tmp
rm -rf qt6

echo "After temp directory cleanup, before qt6 shadertools build"

# Cleanup previous qtshadertools build if it exists
cd /tmp
rm -rf qtshadertools

# Build qt6 shadertools (from the qtshadertools repository)
git clone --depth 1 --branch v${QT6_VERSION} https://code.qt.io/qt/qtshadertools.git
cd qtshadertools
mkdir build && cd build

# Configure via cmake (using Ninja)
cmake -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=/tmp/pkg/qt6_${QT6_VERSION}_amd64/usr/local \
    -DCMAKE_PREFIX_PATH=/tmp/pkg/qt6_${QT6_VERSION}_amd64/usr/local \
    ..

echo "Before build"
read -n 1 -s -r -p "Press any key to continue..."
echo


# Build and install qt6 shadertools.
ninja
ninja install

echo "After build cleaning up file sources"
read -n 1 -s -r -p "Press any key to continue..."
echo


# Cleanup sources after install of qt6 shadertools
cd /tmp
rm -rf qtshadertools

echo "After removing temp folder"
read -n 1 -s -r -p "Press any key to continue..."
echo

# Build qt6 quick (from the qtdeclarative repository)
git clone --depth 1 --branch v${QT6_VERSION} https://code.qt.io/qt/qtdeclarative.git qt6_quick
cd qt6_quick

# Create build directory for qt6 quick
mkdir build && cd build

# Configure via cmake (using Ninja)
cmake -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=/tmp/pkg/qt6_${QT6_VERSION}_amd64/usr/local \
    -DCMAKE_PREFIX_PATH=/tmp/pkg/qt6_${QT6_VERSION}_amd64/usr/local \
    ..

# Build and install qt6 quick.
ninja
ninja install

# Cleanup sources after install of qt6 quick
cd /tmp
rm -rf qt6_quick

# Build deb package
dpkg --build /tmp/pkg/qt6_${QT6_VERSION}_amd64

# Create Package Directory if it doesn't exist
mkdir -p /tmp/pkg/deb

# Copy Package
cp /tmp/pkg/qt6_${QT6_VERSION}_amd64.deb /tmp/pkg/deb/qt6_${QT6_VERSION}_amd64.deb

# Copy Package to NoNVIDIAFinal directory (temporary, appropriate action is to save the package to a repository)
echo "Copying package to NoNVIDIAFinal directory."
cp -v /tmp/pkg/qt6_${QT6_VERSION}_amd64.deb /workspaces/Autonomy_Software/.devcontainer/NoNVIDIAFinal/