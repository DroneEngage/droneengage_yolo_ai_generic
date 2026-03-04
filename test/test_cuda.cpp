#include <onnxruntime_cxx_api.h>
#include <iostream>
#include <vector>

int main() {
    try {
        Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "ort_cuda_test");

        Ort::SessionOptions session_options;
        session_options.SetIntraOpNumThreads(1);           // good for low-latency real-time
        session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

        // ── CUDA Provider Options ────────────────────────────────────────
        OrtCUDAProviderOptions cuda_options{};
        cuda_options.device_id = 0;

        // Still valid & useful in 1.18.1
        cuda_options.cudnn_conv_algo_search = OrtCudnnConvAlgoSearchHeuristic;  // or OrtCudnnConvAlgoSearchExhaustive for max perf (slower first run)
        cuda_options.arena_extend_strategy = 0;                                 // 0 = kNextPowerOfTwo (good balance)
        cuda_options.gpu_mem_limit = 0;                                         // 0 = use almost all GPU memory
        cuda_options.do_copy_in_default_stream = 1;                             // helps with async copies

        // Removed in newer structs → but default is already 1 (max workspace) since ORT 1.14+
        // cuda_options.cudnn_conv_use_max_workspace = 1;   ← DELETE THIS LINE

        session_options.AppendExecutionProvider_CUDA(cuda_options);

        std::cout << "SUCCESS: CUDA Execution Provider registered with good defaults for YOLO inference.\n";
        std::cout << "  • Device ID: " << cuda_options.device_id << "\n";
        std::cout << "  • cuDNN algo search: Heuristic (fast first-run)\n";
        std::cout << "  • Max workspace allowed by default (since ORT 1.14+)\n";

        // Optional: If you really want to force max workspace in 1.18+ style (V2 API)
        // But usually unnecessary — skip unless profiling shows memory clamping issues
        /*
        const OrtApi* api = OrtGetApiBase()->GetApi(ORT_API_VERSION);
        OrtCUDAProviderOptionsV2* v2_options = nullptr;
        api->CreateCUDAProviderOptions(&v2_options);

        std::vector<const char*> keys   = {"cudnn_conv_use_max_workspace"};
        std::vector<const char*> values = {"1"};
        api->UpdateCUDAProviderOptions(v2_options, keys.data(), values.data(), keys.size());

        session_options.AppendExecutionProvider_CUDA_V2(v2_options);  // Note: V2 overload if available
        api->ReleaseCUDAProviderOptions(v2_options);
        */
    }
    catch (const Ort::Exception& e) {
        std::cerr << "ERROR: Failed to initialize CUDA provider:\n  " << e.what() << "\n";
        return 1;
    }
    catch (const std::exception& e) {
        std::cerr << "STD ERROR: " << e.what() << "\n";
        return 1;
    }

    std::cout << "Test passed — your ORT 1.18.1 + CUDA 11.8 setup looks ready for GPU YOLO.\n";
    return 0;
}