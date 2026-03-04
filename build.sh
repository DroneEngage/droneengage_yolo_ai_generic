#!/bin/bash
mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DUSE_ONNX_GPU=ON
make -j4
