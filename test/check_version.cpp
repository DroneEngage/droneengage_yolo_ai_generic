#include <iostream>
#include <onnxruntime_c_api.h>

int main() {
    std::cout << "ONNX Runtime Version: " << OrtGetApiBase()->GetVersionString() << std::endl;
    return 0;
}

