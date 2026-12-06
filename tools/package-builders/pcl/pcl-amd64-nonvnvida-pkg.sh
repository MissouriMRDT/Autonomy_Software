#!/bin/bash
set -euo pipefail

# Set Working Directory
cd /tmp

# Install Variables
PCL_VERSION="1.15.1"
PCL_INTERMEDIATE="1.15"

echo "Package version ${PCL_VERSION} does not exist in the repository. Building the package."

# Delete Old Packages
rm -rf /tmp/pkg
rm -rf /tmp/pcl

# Create Package Directory
mkdir -p /tmp/pkg/pcl_${PCL_VERSION}_amd64/usr/local
mkdir -p /tmp/pkg/pcl_${PCL_VERSION}_amd64/DEBIAN

# Create Control File
{
    echo "Package: pcl-mrdt"
    echo "Version: ${PCL_VERSION}"
    echo "Maintainer: PointCloudLibrary"
    echo "Depends:"
    echo "Architecture: amd64"
    echo "Homepage: https://github.com/PointCloudLibrary/pcl"
    echo "Description: A prebuilt version of pcl. Made by the Mars Rover Design Team."
} > /tmp/pkg/pcl_${PCL_VERSION}_amd64/DEBIAN/control

# Download PointCloudLibrary
git clone --recurse-submodules --depth 1 --branch pcl-${PCL_VERSION} https://github.com/PointCloudLibrary/pcl.git pcl
mkdir pcl/build
cd pcl/build

# Build PointCloudLibrary
cmake \
-D CMAKE_INSTALL_PREFIX=/tmp/pkg/pcl_${PCL_VERSION}_amd64/usr/local \
-D BUILD_examples=ON \
-D BUILD_apps=ON \
-D WITH_QT=OFF \
-D QT_VERSION_MAJOR=6 \
-D CMAKE_BUILD_TYPE=Release ..

# Install PointCloudLibrary
make
make install

# Cleanup Install
cd ../..
rm -rf pcl

# Remove Intermediate Directories.
cd /tmp/pkg/pcl_${PCL_VERSION}_amd64/usr/local
mkdir -p share/pcl && mkdir -p include/pcl
mv share/pcl-${PCL_INTERMEDIATE}/* share/pcl && rm -r share/pcl-${PCL_INTERMEDIATE}
mv include/pcl-${PCL_INTERMEDIATE}/pcl/* include/pcl && rm -r include/pcl-${PCL_INTERMEDIATE}

# Create Package
dpkg --build /tmp/pkg/pcl_${PCL_VERSION}_amd64

# Create Package Directory
mkdir -p /tmp/pkg/deb

# Copy Package
cp /tmp/pkg/pcl_${PCL_VERSION}_amd64.deb /tmp/pkg/deb/pcl_${PCL_VERSION}_amd64.deb

# Copy Package to NoNVIDIAFinal directory (temporary, appropriate action is to save the package to a repository)
echo "Copying package to NoNVIDIAFinal directory."
cp -v /tmp/pkg/pcl_${PCL_VERSION}_amd64.deb /workspaces/Autonomy_Software/.devcontainer/NoNVIDIAFinal/