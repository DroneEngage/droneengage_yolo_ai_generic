#!/bin/bash
mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=DEBUG -DUSE_ONNX_GPU=ON
make -j4
