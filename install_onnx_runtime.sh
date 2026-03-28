#!/bin/bash

# ONNX Runtime Installation Script
# Supports both CPU and GPU versions

set -e

ONNX_VERSION="1.16.3"
INSTALL_DIR="/opt/onnxruntime"
GPU_INSTALL_DIR="/opt/onnxruntime-gpu"
USE_GPU=false

# Parse arguments
while [[ $# -gt 0 ]]; do
    case $1 in
        --gpu)
            USE_GPU=true
            INSTALL_DIR="$GPU_INSTALL_DIR"
            shift
            ;;
        --version)
            ONNX_VERSION="$2"
            shift 2
            ;;
        *)
            echo "Usage: $0 [--gpu] [--version VERSION]"
            echo "  --gpu       Install GPU version with CUDA support"
            echo "  --version   Specify ONNX Runtime version (default: 1.16.3)"
            exit 1
            ;;
    esac
done

echo "Installing ONNX Runtime $ONNX_VERSION..."
if [ "$USE_GPU" = true ]; then
    echo "Mode: GPU (CUDA) support"
else
    echo "Mode: CPU only"
fi

# Check if running as root for system-wide installation
if [ "$EUID" -ne 0 ]; then
    echo "This script installs to system directories. Please run with sudo."
    exit 1
fi

# Create installation directory
mkdir -p "$INSTALL_DIR"
cd "$INSTALL_DIR"

# Determine package name
if [ "$USE_GPU" = true ]; then
    PACKAGE_NAME="onnxruntime-linux-x64-gpu-${ONNX_VERSION}.tgz"
else
    PACKAGE_NAME="onnxruntime-linux-x64-${ONNX_VERSION}.tgz"
fi

# Download URL
DOWNLOAD_URL="https://github.com/microsoft/onnxruntime/releases/download/v${ONNX_VERSION}/${PACKAGE_NAME}"

# Download if not already present
if [ ! -f "$PACKAGE_NAME" ]; then
    echo "Downloading ${PACKAGE_NAME}..."
    wget "$DOWNLOAD_URL"
else
    echo "${PACKAGE_NAME} already exists, skipping download"
fi

# Extract
echo "Extracting..."
tar -xzf "$PACKAGE_NAME"

# The extracted directory structure varies, find the actual files
if [ -d "onnxruntime-linux-x64-${ONNX_VERSION}" ]; then
    SOURCE_DIR="onnxruntime-linux-x64-${ONNX_VERSION}"
elif [ -d "onnxruntime-linux-x64-gpu-${ONNX_VERSION}" ]; then
    SOURCE_DIR="onnxruntime-linux-x64-gpu-${ONNX_VERSION}"
else
    echo "Error: Could not find extracted directory"
    exit 1
fi

# Move files to installation directory
echo "Installing files..."
mv "$SOURCE_DIR/include" .
mv "$SOURCE_DIR/lib" .

# Create symlink for library
cd lib
ln -sf libonnxruntime.so.${ONNX_VERSION} libonnxruntime.so

# Create profile script for environment variables
cat > /etc/profile.d/onnxruntime.sh << EOF
#!/bin/bash
export ONNXRUNTIME_ROOT="$INSTALL_DIR"
export LD_LIBRARY_PATH="\$LD_LIBRARY_PATH:$INSTALL_DIR/lib"
EOF

# Make profile script executable
chmod +x /etc/profile.d/onnxruntime.sh

# Update linker cache
ldconfig

# Create symlink for CPU version if GPU is installed (for compatibility)
if [ "$USE_GPU" = true ] && [ ! -L "/usr/local/lib/libonnxruntime.so" ]; then
    echo "Creating compatibility symlink for GPU version..."
    ln -sf "$INSTALL_DIR/lib/libonnxruntime.so" "/usr/local/lib/libonnxruntime.so"
    ldconfig
fi

echo ""
echo "ONNX Runtime installation completed!"
echo "Installation directory: $INSTALL_DIR"
echo ""
if [ "$USE_GPU" = true ]; then
    echo "GPU version with CUDA support has been installed."
    echo "Make sure you have compatible CUDA drivers installed."
    echo ""
    echo "To verify CUDA support, you can run:"
    echo "  nvidia-smi"
    echo ""
else
    echo "CPU-only version has been installed."
    echo ""
    echo "To install GPU version instead, run:"
    echo "  sudo $0 --gpu"
    echo ""
fi
echo "Environment variables have been set in /etc/profile.d/onnxruntime.sh"
echo "You may need to restart your shell or run: source /etc/profile.d/onnxruntime.sh"
