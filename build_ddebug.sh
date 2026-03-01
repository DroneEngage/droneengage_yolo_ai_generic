#!/bin/bash
mkdir -p build
cd build
cmake -DDDEBUG=ON ..
make -j4
