#include "onnx_runtime_loader.hpp"
#include <dlfcn.h>
#include <cstdlib>
#include <onnxruntime_c_api.h>

namespace de
{
namespace perceive
{
namespace onnx
{

// libonnxruntime is dlopen'd, never linked into de_perceive: the module
// must start on hosts without ONNX Runtime installed (hailo, rknn and
// imx500_udp units), and only needs the library when the 'onnx' backend
// is actually selected (DE-0130).
// DE_ONNXRUNTIME_LIB overrides the search with an explicit path.
static void* loadOnnxRuntime()
{
    const char* override_path = std::getenv("DE_ONNXRUNTIME_LIB");
    if (override_path != nullptr && override_path[0] != '\0')
    {
        return dlopen(override_path, RTLD_NOW | RTLD_GLOBAL);
    }
    static const char* candidates[] = {
        "libonnxruntime.so",
        "libonnxruntime.so.1",
        "libonnxruntime.so.1.18.1",
    };
    for (const char* name : candidates)
    {
        void* handle = dlopen(name, RTLD_NOW | RTLD_GLOBAL);
        if (handle != nullptr) return handle;
    }
    return nullptr;
}

void* ortHandle()
{
    static void* handle = loadOnnxRuntime();
    return handle;
}

bool runtimeAvailable()
{
    return ortHandle() != nullptr;
}

const OrtApi* runtimeApi()
{
    const OrtApiBase* api_base = OrtGetApiBase();
    return api_base != nullptr ? api_base->GetApi(ORT_API_VERSION) : nullptr;
}

}
}
}

// de_perceive does not link libonnxruntime, so this definition stands in
// for the library's own export and forwards to it once dlopen'd. Returns
// nullptr when the runtime is not installed - every call site checks the
// api pointer before use.
extern "C" const OrtApiBase* ORT_API_CALL OrtGetApiBase(void) NO_EXCEPTION
{
    void* handle = de::perceive::onnx::ortHandle();
    if (handle == nullptr) return nullptr;
    using GetApiBaseFn = const OrtApiBase* (*)();
    static const GetApiBaseFn real_fn =
        reinterpret_cast<GetApiBaseFn>(dlsym(handle, "OrtGetApiBase"));
    return real_fn != nullptr ? real_fn() : nullptr;
}
