#!/bin/bash
set -euo pipefail

# Set Working Directory
cd /tmp

# Install Variables
QUILL_VERSION="10.1.0"

echo "Package version ${QUILL_VERSION} does not exist in the repository. Building the package."

# Delete Old Packages
rm -rf /tmp/pkg
rm -rf /tmp/quill

# Create Package Directory
mkdir -p /tmp/pkg/quill_${QUILL_VERSION}_amd64/usr/local
mkdir -p /tmp/pkg/quill_${QUILL_VERSION}_amd64/DEBIAN

# Create Control File
{
    echo "Package: quill-mrdt"
    echo "Version: ${QUILL_VERSION}"
    echo "Maintainer: odygrd"
    echo "Depends:"
    echo "Architecture: amd64"
    echo "Homepage: https://quillcpp.readthedocs.io/en/latest/"
    echo "Description: A prebuilt version of Quill. Made by the Mars Rover Design Team."
} > /tmp/pkg/quill_${QUILL_VERSION}_amd64/DEBIAN/control

# Download Quill
git clone --depth 1 --branch v${QUILL_VERSION} https://github.com/odygrd/quill.git
mkdir quill/build
cd quill/build

# Build Quill
cmake \
-D CMAKE_INSTALL_PREFIX=/tmp/pkg/quill_${QUILL_VERSION}_amd64/usr/local \
-D CMAKE_BUILD_TYPE=Release ..

# Install Quill
make
make install

# Cleanup Install
cd ../..
rm -rf quill

# Create Package
dpkg --build /tmp/pkg/quill_${QUILL_VERSION}_amd64

# Create Package Directory
mkdir -p /tmp/pkg/deb

# Copy Package
cp /tmp/pkg/quill_${QUILL_VERSION}_amd64.deb /tmp/pkg/deb/quill_${QUILL_VERSION}_amd64.deb

# Copy Package to NoNVIDIAFinal directory (temporary, appropriate action is to save the package to a repository)
echo "Copying package to NoNVIDIAFinal directory."
cp -v /tmp/pkg/quill_${QUILL_VERSION}_amd64.deb /workspaces/Autonomy_Software/.devcontainer/NoNVIDIAFinal/