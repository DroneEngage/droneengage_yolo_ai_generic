#ifndef LITERT_RUNTIME_LOADER_H
#define LITERT_RUNTIME_LOADER_H

/**
 * @brief Run-time loader for libLiteRt.so (dlopen, DE-0130 pattern).
 *
 * The litert backend links nothing against LiteRT: the C API entry
 * points are resolved with dlsym after dlopen, so de_perceive builds
 * and starts on hosts that have no LiteRT runtime installed. Only a
 * config with "backend": "litert" ever pays the lookup.
 *
 * DE_LITERT_LIB overrides the search with an explicit library path -
 * the Linux test points it at the libLiteRt.so inside the
 * ai-edge-litert pip wheel; on Android the APK-packaged
 * libLiteRt.so resolves by soname.
 */

#include "litert/c/litert_common.h"
#include "litert/c/litert_environment.h"
#include "litert/c/litert_environment_options.h"
#include "litert/c/litert_layout.h"
#include "litert/c/litert_model.h"
#include "litert/c/litert_model_types.h"
#include "litert/c/litert_options.h"
#include "litert/c/litert_compiled_model.h"
#include "litert/c/litert_tensor_buffer.h"
#include "litert/c/litert_tensor_buffer_requirements.h"
#include "litert/c/litert_tensor_buffer_types.h"

namespace de
{
namespace perceive
{
namespace litert
{

// The dlsym'd LiteRT C API surface the backend uses. Every pointer is
// resolved once after dlopen; api() returns nullptr when the runtime is
// not installed.
struct LiteRtApi
{
    decltype(&LiteRtCreateEnvironment)              CreateEnvironment;
    decltype(&LiteRtDestroyEnvironment)             DestroyEnvironment;
    decltype(&LiteRtCreateModelFromFile)            CreateModelFromFile;
    decltype(&LiteRtDestroyModel)                   DestroyModel;
    decltype(&LiteRtGetNumModelSignatures)          GetNumModelSignatures;
    decltype(&LiteRtGetModelSignature)              GetModelSignature;
    decltype(&LiteRtGetSignatureInputTensorByIndex) GetSignatureInputTensorByIndex;
    decltype(&LiteRtGetSignatureOutputTensorByIndex) GetSignatureOutputTensorByIndex;
    decltype(&LiteRtGetRankedTensorType)            GetRankedTensorType;
    decltype(&LiteRtCreateOptions)                  CreateOptions;
    decltype(&LiteRtDestroyOptions)                 DestroyOptions;
    decltype(&LiteRtSetOptionsHardwareAccelerators) SetOptionsHardwareAccelerators;
    decltype(&LiteRtCreateCompiledModel)            CreateCompiledModel;
    decltype(&LiteRtDestroyCompiledModel)           DestroyCompiledModel;
    decltype(&LiteRtCompiledModelIsFullyAccelerated) CompiledModelIsFullyAccelerated;
    decltype(&LiteRtCompiledModelIsNonCpuFullyAccelerated) CompiledModelIsNonCpuFullyAccelerated;
    decltype(&LiteRtCompiledModelGetErrorMessages)  CompiledModelGetErrorMessages;
    decltype(&LiteRtGetCompiledModelInputBufferRequirements)  GetInputBufferRequirements;
    decltype(&LiteRtGetCompiledModelOutputBufferRequirements) GetOutputBufferRequirements;
    decltype(&LiteRtGetCompiledModelInputTensorLayout)  GetInputTensorLayout;
    decltype(&LiteRtGetCompiledModelOutputTensorLayouts)  GetOutputTensorLayouts;
    decltype(&LiteRtGetTensorBufferRequirementsBufferSize)    GetRequirementsBufferSize;
    decltype(&LiteRtCreateManagedTensorBufferFromRequirements) CreateManagedTensorBufferFromRequirements;
    decltype(&LiteRtDestroyTensorBuffer)            DestroyTensorBuffer;
    decltype(&LiteRtLockTensorBuffer)               LockTensorBuffer;
    decltype(&LiteRtUnlockTensorBuffer)             UnlockTensorBuffer;
    decltype(&LiteRtRunCompiledModel)               RunCompiledModel;
};

// nullptr when libLiteRt.so cannot be dlopen'd or a needed symbol is
// missing - callers report "litert runtime not available" then.
const LiteRtApi* api();

// The dlopen handle (for diagnostics / tests); nullptr when absent.
void* handle();

// true when the API table above resolved fully.
bool runtimeAvailable();

}
}
}

#endif
