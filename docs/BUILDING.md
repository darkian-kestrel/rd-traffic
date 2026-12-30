# Building

Requirements: CMake ≥ 3.20 and a C++20 compiler (GCC/Clang/MSVC). No
third-party dependencies — the core uses only the standard library.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Targets:

| target | description |
|---|---|
| `rdte` | static core library (`librdte.a`) |
| `rdte_tests` | test suite (also registered with CTest) |
| `rdte_scenario` | headless signalised-junction scenario (left-hand traffic) |
| `rdte_godot_consumer` | headless M7 consumer through the C ABI only (adapter contract evidence; accepts an optional network-file path) |
| `rdte_bench` | micro-benchmarks (highway / junction) |
| `rdte_shared` | optional shared library for bindings (`-DRDTE_BUILD_SHARED=ON`) |

Options: `RDTE_BUILD_TESTS`, `RDTE_BUILD_EXAMPLES`, `RDTE_BUILD_BENCHMARKS`
(default ON), `RDTE_ENABLE_SANITIZERS` (GCC/Clang ASan+UBSan).

Examples:

```bash
./build/rdte_scenario                  # LHT signalised junction, 300 s
./build/rdte_bench 500 1000            # highway platoon benchmark
./build/rdte_bench 0 400 junction      # junction benchmark
```

Platform notes: the core is portable C++20 (no POSIX/Win32 APIs in the
library). Windows/MSVC and Android/ARM64 builds use the same CMake project;
only the toolchain differs. A Godot adapter should consume the shared
library through the C ABI in `include/rdte/c_api.h` (see
`adapters/godot/README.md`).

Verified builds (this repository's evidence):

| Platform / compiler | Result |
|---|---|
| Linux x86_64, GCC 15.2 | full suite 480/480, also under ASan+UBSan |
| Linux x86_64, Clang 21.1.8 | full suite 480/480 |
| Shared library (`RDTE_BUILD_SHARED=ON`, GCC) | builds `librdte.so` |
| Windows/MSVC, Android/ARM64 | **not verified** — no toolchain available in the verification environment; the CMake project is toolchain-generic and contains no platform-specific code in the core |
