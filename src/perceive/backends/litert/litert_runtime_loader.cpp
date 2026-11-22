#include "litert_runtime_loader.hpp"
#include <dlfcn.h>
#include <cstdlib>
#include <cstring>

namespace de
{
namespace perceive
{
namespace litert
{

// libLiteRt.so is dlopen'd, never linked into de_perceive: the module
// must start on hosts without LiteRT installed (onnx, hailo, rknn,
// imx500_udp units), and only needs the library when the 'litert'
// backend is actually selected (DE-0130).
// DE_LITERT_LIB overrides the search with an explicit path - the Linux
// parity test points it at the libLiteRt.so inside the ai-edge-litert
// pip wheel. On Android the APK-packaged libLiteRt.so (a DT_NEEDED of
// libde_perceive) resolves by soname.
static void* loadLiteRt()
{
    const char* override_path = std::getenv("DE_LITERT_LIB");
    if (override_path != nullptr && override_path[0] != '\0')
    {
        return dlopen(override_path, RTLD_NOW | RTLD_GLOBAL);
    }
    static const char* candidates[] = {
        "libLiteRt.so",
    };
    for (const char* name : candidates)
    {
        void* h = dlopen(name, RTLD_NOW | RTLD_GLOBAL);
        if (h != nullptr) return h;
    }
    return nullptr;
}

void* handle()
{
    static void* h = loadLiteRt();
    return h;
}

#define LITERT_RESOLVE(field, symbol) \
    table.field = reinterpret_cast<decltype(table.field)>(dlsym(h, symbol)); \
    if (table.field == nullptr) return nullptr;

static const LiteRtApi* resolveApi()
{
    static LiteRtApi table;

    void* h = handle();
    if (h == nullptr) return nullptr;

    LITERT_RESOLVE(CreateEnvironment,              "LiteRtCreateEnvironment")
    LITERT_RESOLVE(DestroyEnvironment,             "LiteRtDestroyEnvironment")
    LITERT_RESOLVE(CreateModelFromFile,            "LiteRtCreateModelFromFile")
    LITERT_RESOLVE(DestroyModel,                   "LiteRtDestroyModel")
    LITERT_RESOLVE(GetNumModelSignatures,          "LiteRtGetNumModelSignatures")
    LITERT_RESOLVE(GetModelSignature,              "LiteRtGetModelSignature")
    LITERT_RESOLVE(GetSignatureInputTensorByIndex, "LiteRtGetSignatureInputTensorByIndex")
    LITERT_RESOLVE(GetSignatureOutputTensorByIndex,"LiteRtGetSignatureOutputTensorByIndex")
    LITERT_RESOLVE(GetRankedTensorType,            "LiteRtGetRankedTensorType")
    LITERT_RESOLVE(CreateOptions,                  "LiteRtCreateOptions")
    LITERT_RESOLVE(DestroyOptions,                 "LiteRtDestroyOptions")
    LITERT_RESOLVE(SetOptionsHardwareAccelerators, "LiteRtSetOptionsHardwareAccelerators")
    LITERT_RESOLVE(CreateCompiledModel,            "LiteRtCreateCompiledModel")
    LITERT_RESOLVE(DestroyCompiledModel,           "LiteRtDestroyCompiledModel")
    LITERT_RESOLVE(CompiledModelIsFullyAccelerated,"LiteRtCompiledModelIsFullyAccelerated")
    LITERT_RESOLVE(CompiledModelIsNonCpuFullyAccelerated, "LiteRtCompiledModelIsNonCpuFullyAccelerated")
    LITERT_RESOLVE(CompiledModelGetErrorMessages,  "LiteRtCompiledModelGetErrorMessages")
    LITERT_RESOLVE(GetInputBufferRequirements,     "LiteRtGetCompiledModelInputBufferRequirements")
    LITERT_RESOLVE(GetOutputBufferRequirements,    "LiteRtGetCompiledModelOutputBufferRequirements")
    LITERT_RESOLVE(GetInputTensorLayout,           "LiteRtGetCompiledModelInputTensorLayout")
    LITERT_RESOLVE(GetOutputTensorLayouts,         "LiteRtGetCompiledModelOutputTensorLayouts")
    LITERT_RESOLVE(GetRequirementsBufferSize,      "LiteRtGetTensorBufferRequirementsBufferSize")
    LITERT_RESOLVE(CreateManagedTensorBufferFromRequirements,
                   "LiteRtCreateManagedTensorBufferFromRequirements")
    LITERT_RESOLVE(DestroyTensorBuffer,            "LiteRtDestroyTensorBuffer")
    LITERT_RESOLVE(LockTensorBuffer,               "LiteRtLockTensorBuffer")
    LITERT_RESOLVE(UnlockTensorBuffer,             "LiteRtUnlockTensorBuffer")
    LITERT_RESOLVE(RunCompiledModel,               "LiteRtRunCompiledModel")

    return &table;
}

const LiteRtApi* api()
{
    static const LiteRtApi* table = resolveApi();
    return table;
}

bool runtimeAvailable()
{
    return api() != nullptr;
}

#undef LITERT_RESOLVE

}
}
}
