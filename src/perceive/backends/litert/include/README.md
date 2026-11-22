# Vendored LiteRT C API headers

Public LiteRT C API headers, copied unmodified from
[google-ai-edge/LiteRT](https://github.com/google-ai-edge/LiteRT)
tag `v2.3.2` (Apache License 2.0 — the license header is kept in every
file).

The `litert` perceive backend compiles against these headers and
dlopen's `libLiteRt.so` at run time, so de_perceive builds and starts
on hosts with no LiteRT runtime installed (the same pattern the onnx
backend uses for libonnxruntime, DE-0130).

On Android the runtime libraries come from the official Google Maven
AARs (`com.google.ai.edge.litert:litert:2.3.2` -> `libLiteRt.so` and
`litert-gpu:2.3.2` -> `libLiteRtClGlAccelerator.so`), fetched by
`deNative/third_party/build_deps.sh` in the andruav_android_app repo —
the AAR version and this header tag must move together.

`build_common/build_config.h` is the upstream
`litert/build_common/config/build_config_gpu.h` config header; upstream
generates `build_config.h` from it. It only disables the NPU
constants — the GPU (OpenCL/GL) surface these headers declare is what
the Android `litert-gpu` AAR implements.
