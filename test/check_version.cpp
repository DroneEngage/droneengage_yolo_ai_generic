#include <iostream>
#include <onnxruntime_c_api.h>

int main() {
    std::cout << "ONNX Runtime Version: " << ORT_VERSION_STR << std::endl;
    return 0;
}

