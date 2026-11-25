import os
import re
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache
from pathlib import Path, PureWindowsPath

LLVM = Path("/opt/homebrew/opt/llvm/bin")
LLD = Path("/opt/homebrew/opt/lld/bin/lld-link")
PROFILE = r"'\$\(Configuration\)\|\$\(Platform\)'=='profile\|x64'"
DLLS = ("PxFoundation", "PxPvdSDK", "PhysXCommon", "PhysX", "PhysXCooking")
FLAGS = {"precise": "/fp:precise", "fast": "/fp:fast"}


def project_path(root, name):
    shared = root / "PxShared/src/compiler/vc14win64" / f"{name}.vcxproj"
    return shared if shared.exists() else root / "PhysX_3.4/Source/compiler/vc14win64" / f"{name}.vcxproj"


def resolve(base, value):
    return (base / Path(*PureWindowsPath(value).parts)).resolve()


@lru_cache(maxsize=None)
def project(root, name):
    path = project_path(root, name)
    text = path.read_text(encoding="utf-8", errors="replace")
    block = re.search(rf"<ItemDefinitionGroup Condition=\"{PROFILE}\">(.*?)</ItemDefinitionGroup>", text, re.S).group(1)
    tag = lambda t: (re.search(f"<{t}>(.*?)</{t}>", block, re.S) or [None, ""])[1]
    groups = re.findall(rf"<PropertyGroup\s+Condition=\"{PROFILE}\"[^>]*>(.*?)</PropertyGroup>", text, re.S)
    kind = next(m.group(1) for g in groups if (m := re.search(r"<ConfigurationType>(\w+)", g)))
    target = next(m.group(1) for g in groups if (m := re.search(r"<TargetName>([^<]+)</TargetName>", g))).replace("$(ProjectName)", name)
    base = path.parent
    defines = [d.replace("PX_NVTX=1", "PX_NVTX=0") for d in tag("PreprocessorDefinitions").split(";") if d and not d.startswith("%")]
    includes = [str(resolve(base, i)) for i in tag("AdditionalIncludeDirectories").split(";") if i and not i.startswith("%")]
    custom = re.findall(rf'<CustomBuild Include="([^"]+)">.*?<Command Condition="{PROFILE}">([^<]*)</Command>', text, re.S)
    sources = [(resolve(base, s), ()) for s in re.findall(r'<ClCompile Include="([^"]+)"', text)]
    sources += [(resolve(base, s), tuple(f for a in re.findall(r"/arch:\w+", c) for f in (a, "-mfma", "-ffp-contract=off"))) for s, c in custom if s.endswith(".cpp")]
    refs = [Path(PureWindowsPath(r).name).stem for r in re.findall(r'<ProjectReference Include="([^"]+)"', text)]
    return {"name": name, "kind": kind, "target": target, "defines": defines, "includes": includes, "sources": sources, "refs": refs}


def compile_one(args):
    command, obj = args
    if obj.exists():
        return obj
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(result.stdout[-3000:] + result.stderr[-3000:])
    return obj


def objects(root, xwin, out, fp, name, pool):
    p = project(root, name)
    folder = out / "obj" / name
    folder.mkdir(parents=True, exist_ok=True)
    system = [f"/imsvc{d}" for d in (out / "compat", xwin / "crt/include", xwin / "sdk/include/ucrt", xwin / "sdk/include/um", xwin / "sdk/include/shared")]
    def command(source, index):
        src, extra = source
        obj = folder / f"{index:03d}_{src.stem}.obj"
        return [str(LLVM / "clang-cl"), "--target=x86_64-pc-windows-msvc", "/c", "/O2", FLAGS[fp], *extra, "/GR-", "/GS-", "/MD", "/EHs-c-", "/w",
                *system, *[f"/D{d}" for d in p["defines"]], *[f"/I{i}" for i in p["includes"]], f"/Fo{obj}", "--", str(src)], obj
    return list(pool.map(compile_one, [command(s, i) for i, s in enumerate(p["sources"])]))


def static_closure(root, name):
    p = project(root, name)
    return [r for r in p["refs"] if project(root, r)["kind"] == "StaticLibrary"]


def dll_refs(root, name):
    return [r for r in project(root, name)["refs"] if project(root, r)["kind"] == "DynamicLibrary"]


def archive(out, name, objs):
    lib = out / "obj" / f"{name}.lib"
    result = subprocess.run([str(LLVM / "llvm-lib"), "/nologo", f"/out:{lib}", *map(str, objs)], capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(result.stdout + result.stderr)
    return lib


def link(root, xwin, out, name, objs):
    p = project(root, name)
    dll = out / f"{p['target']}.dll"
    imports = [str(out / f"{project(root, r)['target']}.lib") for r in dll_refs(root, name)]
    command = [str(LLD), "/dll", "/nologo", "/Brepro", f"/out:{dll}", f"/implib:{out / (p['target'] + '.lib')}",
               f"/libpath:{xwin / 'crt/lib/x86_64'}", f"/libpath:{xwin / 'sdk/lib/um/x86_64'}", f"/libpath:{xwin / 'sdk/lib/ucrt/x86_64'}",
               *map(str, objs), *imports, "msvcrt.lib", "ucrt.lib", "vcruntime.lib", "kernel32.lib", "user32.lib", "advapi32.lib", "ws2_32.lib", "shell32.lib"]
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(result.stdout[-5000:] + result.stderr[-5000:])
    return dll


MSVC_UNION = re.compile(r"(\(\w+\)|\b\w+)\.m128_(u16|u32)\[")
UNION_HEADER = "PxShared/src/foundation/include/windows/PsWindowsInlineAoS.h"
CLOTH_TYPES = "PhysX_3.4/Source/LowLevelCloth/src/sse2/SimdTypes.h"
CLOTH_HELPERS = "PhysX_3.4/Source/LowLevelCloth/src/sse2/SwCollisionHelpers.h"


def union_access(text):
    assert len(MSVC_UNION.findall(text)) == 32
    fixed = MSVC_UNION.sub(lambda m: f"((Px{m.group(2).upper()}*)&{m.group(1) if m.group(1).startswith('(') else '(' + m.group(1) + ')'})[", text)
    assert "m128_u" not in fixed
    return fixed


def replace_once(old, new):
    def apply(text):
        assert text.count(old) == 1
        return text.replace(old, new)
    return apply


PATCHES = {
    UNION_HEADER: union_access,
    CLOTH_HELPERS: replace_once("_BitScanForward(&result, unsigned long(mask));", "_BitScanForward(&result, (unsigned long)(mask));"),
    CLOTH_TYPES: replace_once("#if defined _MSC_VER && !(defined NV_SIMD_USE_NAMESPACE", "#if defined _MSC_VER && !defined __clang__ && !(defined NV_SIMD_USE_NAMESPACE"),
}


def patched_source(root, out):
    tree = out / "src"
    if not (tree / UNION_HEADER).exists():
        for part in ("PhysX_3.4/Source", "PhysX_3.4/Include", "PxShared", "Externals/nvToolsExt"):
            shutil.copytree(root / part, tree / part, symlinks=True, dirs_exist_ok=True)
    for name, patch in PATCHES.items():
        (tree / name).write_text(patch((root / name).read_text(encoding="utf-8", errors="surrogateescape")), encoding="utf-8", errors="surrogateescape")
    return tree


def main(root, xwin, out, fp):
    (out / "compat").mkdir(parents=True, exist_ok=True)
    (out / "compat" / "typeinfo.h").write_text("#include <typeinfo>\n")
    root = patched_source(root, out)
    with ThreadPoolExecutor(os.cpu_count()) as pool:
        built = [link(root, xwin, out, name, objects(root, xwin, out, fp, name, pool) + [archive(out, n, objects(root, xwin, out, fp, n, pool)) for n in static_closure(root, name)]) for name in DLLS]
    print("\n".join(map(str, built)))


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(), Path(sys.argv[3]).resolve(), sys.argv[4] if len(sys.argv) > 4 else "precise")
