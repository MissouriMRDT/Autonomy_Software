#!/bin/bash
set -euo pipefail

# Set Working Directory
cd /tmp

# Install Variables
OPENMS_VERSION="3.4.1"

echo "Building openms version ${OPENMS_VERSION}."

# Delete Old Packages
rm -rf /tmp/pkg
rm -rf /tmp/OpenMS

# Create Package Directory
mkdir -p /tmp/pkg/openms_${OPENMS_VERSION}_amd64/usr/local
mkdir -p /tmp/pkg/openms_${OPENMS_VERSION}_amd64/DEBIAN

# Create Control File
{
    echo "Package: openms-mrdt"
    echo "Version: ${OPENMS_VERSION}"
    echo "Maintainer: OpenMS"
    echo "Depends:"
    echo "Architecture: amd64"
    echo "Homepage: https://github.com/OpenMS/OpenMS.git"
    echo "Description: A prebuilt version of OpenMS. Made by the Mars Rover Design Team."
} > /tmp/pkg/openms_${OPENMS_VERSION}_amd64/DEBIAN/control

# Apt install some stuff needed for building (from OpenMS build instructions).
# Add "universe" and update:
#sudo add-apt-repository universe
# sudo apt update
 
# Required dependencies:
sudo apt-get -qq install -y \
  autoconf \
  autoconf-archive \
  automake \
  build-essential \
  cmake \
  git \
  libtool \
  ninja-build \
  patch \
  pkg-config \
  libsvm-dev

# Download OpenMS
git clone --depth 1 --branch release/${OPENMS_VERSION} https://github.com/OpenMS/OpenMS.git

# Prepare contrib build. (all deps from source)
cd OpenMS
git submodule update --init contrib

mkdir contrib-build
cd contrib-build
cmake -DBUILD_TYPE=ALL -DNUMBER_OF_JOBS=$(nproc) ../contrib
make -j$(nproc)
cd ..

# Build OpenMS out-of-source.
echo "Building OpenMS."
mkdir openms-build
cd openms-build

cmake -G Ninja \
    -DCMAKE_INSTALL_PREFIX=/tmp/pkg/openms_${OPENMS_VERSION}_amd64/usr/local \
    -DCMAKE_BUILD_TYPE=Release \
    -DOPENMS_CONTRIB_LIBS="$(realpath ../contrib-build)" \
    -DBOOST_USE_STATIC=ON \
    -DWITH_GUI=OFF \
    -DHAS_XSERVER=OFF \
    -DENABLE_DOCS=OFF \
    ..

ninja -j$(nproc)
ninja install

# Cleanup sources after install
cd ..
rm -rf OpenMS contrib-build openms-build

# Create Package
dpkg --build /tmp/pkg/openms_${OPENMS_VERSION}_amd64

# Create Package Directory
mkdir -p /tmp/pkg/deb

# Copy Package
cp /tmp/pkg/openms_${OPENMS_VERSION}_amd64.deb /tmp/pkg/deb/openms_${OPENMS_VERSION}_amd64.deb

# Copy Package to NoNVIDIAFinal directory (temporary, appropriate action is to save the package to a repository)
echo "Copying package to NoNVIDIAFinal directory."
cp -v /tmp/pkg/openms_${OPENMS_VERSION}_amd64.deb /workspaces/Autonomy_Software/.devcontainer/NoNVIDIAFinal/