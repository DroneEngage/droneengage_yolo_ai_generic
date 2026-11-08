#ifndef ONNX_RUNTIME_LOADER_H
#define ONNX_RUNTIME_LOADER_H

struct OrtApi;

namespace de
{
namespace perceive
{
namespace onnx
{

// The ONNX Runtime api table, or nullptr when libonnxruntime is not
// installed on this host. The library is dlopen'd lazily, so the module
// still starts on units that run other backends without ONNX Runtime.
const OrtApi* runtimeApi();

// True when libonnxruntime was found and dlopen'd.
bool runtimeAvailable();

}
}
}

#endif // ONNX_RUNTIME_LOADER_H
