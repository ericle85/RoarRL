#!/bin/sh
set -eu
root=$(cd "$(dirname "$0")/../../.." && pwd)
here="$root/roarsim_research/pipelines/source_swap"
out="$here/build"
xwin=/private/tmp/xwin-sdk
llvm=/opt/homebrew/opt/llvm/bin
lld=/opt/homebrew/opt/lld/bin/lld-link
mkdir -p "$out"
cat > "$out/shim.def" <<'EOF'
EXPORTS
    replacement
    monza_swap_status
EOF
"$llvm/clang-cl" --target=x86_64-pc-windows-msvc /c /O2 /fp:precise /MT /EHs-c- /GR- /GS- /w \
    /imsvc "$xwin/crt/include" /imsvc "$xwin/sdk/include/ucrt" /imsvc "$xwin/sdk/include/um" /imsvc "$xwin/sdk/include/shared" \
    /Fo"$out/update_drag_swap.obj" -- "$here/update_drag_swap.cpp"
"$lld" /dll /nologo /Brepro /out:"$out/update_drag_swap.dll" \
    /libpath:"$xwin/crt/lib/x86_64" /libpath:"$xwin/sdk/lib/um/x86_64" /libpath:"$xwin/sdk/lib/ucrt/x86_64" \
    "$out/update_drag_swap.obj" /def:"$out/shim.def" libcmt.lib libucrt.lib libvcruntime.lib kernel32.lib
chmod +x "$here/build.sh"
