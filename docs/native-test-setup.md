# Host toolchain for native unit tests (Windows)

`pio test -e native` builds the suites in `firmware/test/` with a **host**
C/C++ compiler. PlatformIO's native platform ships none: its builder invokes
`gcc`, `g++` and `ar` **by name** through the shell, and explicitly deletes
`CC`/`CXX` from its build environment (`platforms/native/builder/main.py`),
so env vars cannot steer it — the program *names* must simply resolve via
PATH. Two ways to provide them:

## Option A — MinGW-w64 (the standard route)

Install MinGW-w64 (MSYS2, a winlibs zip, or your package manager of choice)
and make sure `gcc`, `g++` and `ar` are on PATH. Then plain
`pio test -e native` works, no project-local anything.

## Option B — reuse Visual Studio's LLVM clang (zero installs)

If the machine has VS Build Tools with the LLVM component, `clang.exe` is
already a drop-in replacement for the gcc-named tools here: it accepts
GCC-style flags and links against the MSVC toolchain it auto-detects.

1. Locate the binaries (adjust the VS version / arch):

   ```
   C:\Program Files (x86)\Microsoft Visual Studio\<ver>\BuildTools\VC\Tools\Llvm\x64\bin\clang.exe
   C:\Program Files (x86)\Microsoft Visual Studio\<ver>\BuildTools\VC\Tools\Llvm\x64\bin\llvm-ar.exe
   ```

2. Create `firmware/.local/bin/` (gitignored) with three shims:

   `gcc.cmd` and `g++.cmd` (identical content):

   ```bat
   @echo off
   "C:\full\path\to\clang.exe" %*
   ```

   `ar.cmd`:

   ```bat
   @echo off
   "C:\full\path\to\llvm-ar.exe" %*
   ```

   (clang picks C vs C++ from the file extension, so the same clang serves
   Unity's `unity.c` and the C++ test sources.)

3. Run the tests with that dir on PATH, from `firmware/`:

   ```sh
   # Git Bash
   PATH="$PWD/.local/bin:$PATH" pio test -e native
   ```

   or keep a gitignored `firmware/test-native.sh` runner:

   ```sh
   #!/usr/bin/env bash
   set -e
   cd "$(dirname "$0")"
   export PATH="$PWD/.local/bin:$PATH"
   exec pio test -e native "$@"
   ```

Everything under `firmware/.local/` and `firmware/test-native.sh` is
gitignored on purpose — workstation-specific, never published. The repo
itself only ever requires "a host compiler on PATH" (Option A anywhere,
Option B on VS-only Windows boxes).

Linux/macOS need nothing: the system compiler is on PATH already (this is
also what the M6 CI runners will use).