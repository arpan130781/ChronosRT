#!/usr/bin/env bash
set -u

echo "================================================================="
echo "ChronosRT Environment Readiness Check"
echo "================================================================="
echo "OS      : $(uname -s) $(uname -r) ($(uname -m))"
if command -v sw_vers >/dev/null 2>&1; then
    echo "macOS   : $(sw_vers -productVersion) ($(sw_vers -buildVersion))"
fi
echo "-----------------------------------------------------------------"

check_cmd() {
    local name="$1"
    local ver_flag="${2:---version}"
    if command -v "$name" >/dev/null 2>&1; then
        local path
        path="$(command -v "$name")"
        local ver
        ver="$("$name" "$ver_flag" 2>&1 | head -n 1 || true)"
        printf "[FOUND]   %-22s -> %s (%s)\n" "$name" "$path" "$ver"
        return 0
    else
        printf "[MISSING] %-22s -> not on PATH\n" "$name"
        return 1
    fi
}

echo "--- Core C++ & Build Toolchain ---"
check_cmd git --version || true
check_cmd clang++ --version || true
if [ -x "/opt/homebrew/opt/gcc/bin/g++-14" ]; then
    echo "[WARN]    g++-14                 -> /opt/homebrew/opt/gcc/bin/g++-14 (Darwin 24 build; incompatible out-of-the-box on macOS 27)"
fi
if [ -d "/opt/homebrew/opt/libomp" ]; then
    echo "[FOUND]   libomp                 -> /opt/homebrew/opt/libomp (OpenMP runtime for Apple Clang)"
fi
check_cmd cmake --version || true
check_cmd ninja --version || true
check_cmd make --version || true

echo ""
echo "--- Python & Scientific Stack ---"
check_cmd python3 --version || true
if [ -x "/opt/homebrew/opt/python@3.13/bin/python3.13" ]; then
    echo "[FOUND]   python3.13             -> /opt/homebrew/opt/python@3.13/bin/python3.13"
    for pkg in numpy scipy pandas matplotlib pytest cocotb; do
        if /opt/homebrew/opt/python@3.13/bin/python3.13 -c "import $pkg" >/dev/null 2>&1; then
            echo "  [PKG OK] $pkg (python3.13)"
        else
            echo "  [PKG MISSING] $pkg (python3.13)"
        fi
    done
fi
if [ -x ".venv/bin/python3" ]; then
    echo "[FOUND]   project .venv          -> $(pwd)/.venv/bin/python3"
    for pkg in numpy scipy pandas matplotlib pytest cocotb; do
        if .venv/bin/python3 -c "import $pkg" >/dev/null 2>&1; then
            echo "  [PKG OK] $pkg (.venv)"
        else
            echo "  [PKG MISSING] $pkg (.venv)"
        fi
    done
fi

echo ""
echo "--- FPGA RTL, Synthesis & Verification (Phase 5+) ---"
if [ -d "third_party/oss-cad-suite/bin" ]; then
    export PATH="$(pwd)/third_party/oss-cad-suite/bin:$PATH"
fi
check_cmd verilator --version || true
check_cmd yosys -V || true
check_cmd nextpnr-himbaechel --version || true
check_cmd gowin_pack --help >/dev/null 2>&1 && echo "[FOUND]   gowin_pack             -> $(command -v gowin_pack)" || echo "[MISSING] gowin_pack             -> not on PATH"
check_cmd iverilog -V || true
check_cmd cocotb-config --version || true
check_cmd gtkwave --version || true
check_cmd surfer --version || true

echo ""
echo "--- Java / JavaFX & Optional Emulation (Advanced) ---"
if command -v java >/dev/null 2>&1; then
    echo "[FOUND]   java                   -> $(command -v java) ($(java -version 2>&1 | head -n 1))"
else
    echo "[MISSING] java"
fi
check_cmd mvn --version || true
check_cmd gradle --version || true
check_cmd qemu-system-arm --version || true
check_cmd arm-none-eabi-gcc --version || true

echo "================================================================="
echo "Check complete. Missing Phase 5+ tools are documented in docs/toolchain_compatibility.md."
