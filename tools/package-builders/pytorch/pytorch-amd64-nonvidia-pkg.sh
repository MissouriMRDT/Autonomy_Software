#!/bin/bash
set -euo pipefail

# Set Working Directory
cd /tmp

# Install Variables
TORCH_VERSION="2.8.0"

echo "Package version ${TORCH_VERSION} does not exist in the repository. Building the package."

# Delete Old Packages
rm -rf /tmp/pkg
rm -rf /tmp/libtorch

# Create Package Directory
mkdir -p /tmp/pkg/pytorch_${TORCH_VERSION}_amd64/usr/local
mkdir -p /tmp/pkg/pytorch_${TORCH_VERSION}_amd64/DEBIAN

# Create Control File
{
    echo "Package: pytorch-mrdt"
    echo "Version: ${TORCH_VERSION}"
    echo "Maintainer: pytorch"
    echo "Depends:"
    echo "Architecture: amd64"
    echo "Homepage: https://pytorch.org/cppdocs/"
    echo "Description: A prebuilt version of Torch. Made by the Mars Rover Design Team."
} > /tmp/pkg/pytorch_${TORCH_VERSION}_amd64/DEBIAN/control


#https://download.pytorch.org/libtorch/cpu/libtorch-shared-with-deps-2.15.0%2Bcpu.zip

# Download Torch
wget -O torch.zip https://download.pytorch.org/libtorch/cpu/libtorch-shared-with-deps-${TORCH_VERSION}%2Bcpu.zip
unzip torch.zip
# rm torch.zip
cd libtorch

# Install Torch
mkdir -p /tmp/pkg/pytorch_${TORCH_VERSION}_amd64/usr/include
mkdir -p /tmp/pkg/pytorch_${TORCH_VERSION}_amd64/usr/lib
mkdir -p /tmp/pkg/pytorch_${TORCH_VERSION}_amd64/usr/share
cp -r /tmp/libtorch/include/* /tmp/pkg/pytorch_${TORCH_VERSION}_amd64/usr/include/
cp -r /tmp/libtorch/lib/* /tmp/pkg/pytorch_${TORCH_VERSION}_amd64/usr/lib/
cp -r /tmp/libtorch/share/* /tmp/pkg/pytorch_${TORCH_VERSION}_amd64/usr/share/


# Cleanup Install
rm -rf libtorch

# Create Package
dpkg --build /tmp/pkg/pytorch_${TORCH_VERSION}_amd64

# Create Package Directory
mkdir -p /tmp/pkg/deb

# Copy Package
cp /tmp/pkg/pytorch_${TORCH_VERSION}_amd64.deb /tmp/pkg/deb/pytorch_${TORCH_VERSION}_amd64.deb

# Copy Package to NoNVIDIAFinal directory (temporary, appropriate action is to save the package to a repository)
echo "Copying package to NoNVIDIAFinal directory."
cp -v /tmp/pkg/pytorch_${TORCH_VERSION}_amd64.deb /workspaces/Autonomy_Software/.devcontainer/NoNVIDIAFinal/