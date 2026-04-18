#!/bin/bash
mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=DEBUG -DUSE_ONNX_GPU=ON -DBUILD_RKNN_APP=OFF
make -j4
