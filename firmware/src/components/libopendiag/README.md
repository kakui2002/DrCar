# libopendiag — 跨平台纯 C 诊断协议核心库

- **作者**：郭知秋、Grok Bot
- **许可证**：GPL-3.0-or-later（与合并后的 OpenDIAG 固件一致）
- **语言标准**：纯 C（C99 / C11），无 C++、无 Arduino、无 ESP-IDF 依赖

## 设计特性

1. **零外部依赖**：仅依赖标准 C 头文件（`stdint.h`、`stdbool.h`、`stddef.h`、`string.h`、`stdio.h`、`ctype.h`）。
2. **零动态内存分配**：不调用 `malloc` / `free`，所有状态机与缓冲区由调用方分配。
3. **无全局可变状态**：所有上下文（`od_isotp_ctx_t`、`od_elm_ctx_t`）均通过句柄传入，天然可重入、线程安全。
4. **字节序无关**：所有多字节字段均采用显式位移序列化/反序列化，适配 x86_64、ARM64、Xtensa 等大小端平台。
5. **稳定 C ABI**：单一头文件 `include/opendiag.h`（带 `extern "C"` 保护与版本号接口 `od_api_version()`），便于 Android (JNI/NDK)、iOS (Swift C interop)、Windows (MSVC/MinGW) 和 macOS 客户端直接复用。

## 编译与测试

### Linux / macOS
```bash
cmake -B build_host -S components/libopendiag
cmake --build build_host
ctest --test-dir build_host --output-on-failure
./build_host/opendiag_cli
```

### Windows (MinGW-w64 交叉编译示例)
```bash
cmake -B build_win -S components/libopendiag \
  -DCMAKE_SYSTEM_NAME=Windows \
  -DCMAKE_C_COMPILER=x86_64-w64-mingw32-gcc \
  -DOPENDIAG_BUILD_TESTS=OFF
cmake --build build_win
```

### Android NDK (arm64-v8a 示例)
```bash
cmake -B build_android -S components/libopendiag \
  -DCMAKE_TOOLCHAIN_FILE=$ANDROID_NDK_HOME/build/cmake/android.toolchain.cmake \
  -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-24 \
  -DOPENDIAG_BUILD_TESTS=OFF
cmake --build build_android
```

## 许可证与未来闭源 App 商店发布说明

本库当前整体采用 **GPL-3.0** 许可，以兼容合并的上游开源项目（如 `maximus64/opendiag-arduino` 与 `muki01/OBD2_K-line_Reader`）。

> **重要提示**：如果未来需要将客户端 App 以**闭源**形式上架 Apple App Store 或 Google Play，则**不得**直接链接包含 GPL-3.0 衍生代码的模块（参见根目录 `THIRD_PARTY.md` 中的逐文件溯源表，主要是 `od_j1850.c` 中源自 `maximus64` 的 CRC-8 以及 `od_kwp.c` 中移植自 `muki01` 的 5-baud/KW 逻辑）。届时需将该部分替换为完全自研的净室实现，方可重新以 LGPL 或 MIT 许可发布 `libopendiag`。
