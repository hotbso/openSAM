# Agent Instructions

## Build Environment & Toolchain
- **OS & Subsystem:** Windows with MSYS2 **CLANG64** (`C:/msys64/clang64`).
- **Forbidden Toolchains:** Do **not** use MSVC (`cl.exe`), Visual Studio generators, Cygwin, or MSYS2 `MINGW64`/`UCRT64`/`MSYS` toolchains. Do **not** pass MSVC flags (`/EHsc`, `/W4`, `/MD`, etc.).
- **Compiler & Tools:**
  - C Compiler: `C:/msys64/clang64/bin/clang.exe`
  - C++ Compiler: `C:/msys64/clang64/bin/clang++.exe`
  - Generator: Ninja (`C:/msys64/clang64/bin/ninja.exe`)
  - CMake: `C:/msys64/clang64/bin/cmake.exe`
- **PATH & Shell Execution:**
  - When running commands in PowerShell or `cmd.exe`, prepend `C:\msys64\clang64\bin;C:\msys64\usr\bin` to `PATH` before invoking `cmake`, `ninja`, `ctest`, or compiled `.exe` binaries so `libc++` and runtime DLLs resolve properly.
  - If using an MSYS2 bash shell, ensure `MSYSTEM=CLANG64` and `CHERE_INVOKING=1`.

## Configure, Build & Test Commands
Always use `CMakePresets.json` instead of passing manual `-G` or `-DCMAKE_*` flags:

```powershell
# PowerShell example (ensure CLANG64 is first on PATH)
$env:PATH = "C:\msys64\clang64\bin;C:\msys64\usr\bin;$env:PATH"

# Configure
cmake --preset win

# Build
cmake --build --preset win

# Test
ctest --preset win --output-on-failure
