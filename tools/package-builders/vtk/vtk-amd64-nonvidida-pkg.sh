#!/bin/bash
set -euo pipefail

# Set Working Directory
cd /tmp

# Install Variables
VTK_VERSION="9.5.1"

echo "Package version ${VTK_VERSION} does not exist in the repository. Building the package."

# Installing qt6 dependency directly. This might break things if it doesn't install the same version as the qt6 file but I guess we live and learn
sudo apt-get update
sudo apt-get install -y \
    qt6-base-dev \
    qt6-base-dev-tools \
    qt6-declarative-dev \
    qt6-tools-dev \
    qt6-tools-dev-tools \
    libqt6opengl6-dev

# Delete Old Packages
rm -rf /tmp/pkg
rm -rf /tmp/VTK

# Create Package Directory
mkdir -p /tmp/pkg/vtk_${VTK_VERSION}_amd64/usr/local
mkdir -p /tmp/pkg/vtk_${VTK_VERSION}_amd64/DEBIAN

# Create Control File
{
    echo "Package: vtk-mrdt"
    echo "Version: ${VTK_VERSION}"
    echo "Maintainer: VTK"
    echo "Depends:"
    echo "Architecture: amd64"
    echo "Homepage: https://github.com/Kitware/VTK.git"
    echo "Description: A prebuilt version of VTK. Made by the Mars Rover Design Team."
} > /tmp/pkg/vtk_${VTK_VERSION}_amd64/DEBIAN/control

# Download VTK
git clone --recurse-submodules --depth 1 --branch v${VTK_VERSION} https://github.com/Kitware/VTK.git

# Build VTK
cd VTK
mkdir build && cd build
cmake \
    -DCMAKE_INSTALL_PREFIX=/tmp/pkg/vtk_${VTK_VERSION}_amd64/usr/local \
    -DVTK_QT_VERSION=6 \
    -DVTK_GROUP_ENABLE_Qt=YES \
    -DQt6_DIR="/usr/local/lib/cmake/Qt6" \
    -DQt6Quick_DIR="/usr/local/lib/cmake/Qt6Quick" \
    -DCMAKE_PREFIX_PATH="/usr/local/" \
    -DCMAKE_FIND_DEBUG_MODE=TRUE \
    -DQT_DEBUG_FIND_PACKAGE=ON \
    ..
make
make install

# Cleanup Build Files
cd ../..
rm -rf VTK

# Create Package
dpkg --build /tmp/pkg/vtk_${VTK_VERSION}_amd64

# Create Package Directory
mkdir -p /tmp/pkg/deb

# Copy Package
cp /tmp/pkg/vtk_${VTK_VERSION}_amd64.deb /tmp/pkg/deb/vtk_${VTK_VERSION}_amd64.deb

# Copy Package to NoNVIDIAFinal directory (temporary, appropriate action is to save the package to a repository)
echo "Copying package to NoNVIDIAFinal directory."
cp -v /tmp/pkg/vtk_${VTK_VERSION}_amd64.deb /workspaces/Autonomy_Software/.devcontainer/NoNVIDIAFinal/