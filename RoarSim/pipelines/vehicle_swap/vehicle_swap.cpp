#include <windows.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include "PxRigidBody.h"
#include "extensions/PxRigidBodyExt.h"

#include "vehicle_swap_extern.inc"

template <typename F>
static F exeFunction(uint32_t rva) {
    return reinterpret_cast<F>(reinterpret_cast<uint8_t*>(GetModuleHandleW(nullptr)) + rva);
}

namespace physx {
PxVec3 PxRigidBodyExt::getVelocityAtPos(const PxRigidBody& body, const PxVec3& pos) {
    return exeFunction<PxVec3 (*)(const PxRigidBody&, const PxVec3&)>(rvaGetVelocityAtPos)(body, pos);
}
void PxRigidBodyExt::addForceAtPos(PxRigidBody& body, const PxVec3& force, const PxVec3& pos, PxForceMode::Enum mode, bool wakeup) {
    exeFunction<void (*)(PxRigidBody&, const PxVec3&, const PxVec3&, PxForceMode::Enum, bool)>(rvaAddForceAtPos)(body, force, pos, mode, wakeup);
}
}

struct Patch { uint32_t rva; uint32_t size; const char* name; };

static const Patch patches[] = {
#include "vehicle_swap_table.inc"
};

static const uint8_t expectedPrefix[] = {
#include "vehicle_swap_check.inc"
};

static long patched = 0, skipped = 0, failed = 0;

extern "C" __declspec(dllexport) long monza_swap_status() { return patched; }

static uint8_t* nearPage(uint8_t* base, size_t bytes) {
    for (uintptr_t at = reinterpret_cast<uintptr_t>(base) + 0x0B000000; at < reinterpret_cast<uintptr_t>(base) + 0x70000000; at += 0x10000) {
        void* page = VirtualAlloc(reinterpret_cast<void*>(at), bytes, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE);
        if (page) return static_cast<uint8_t*>(page);
    }
    return nullptr;
}

static void install(HMODULE self) {
    FILE* log = std::fopen("Z:\\tmp\\monza_vehicle_swap.log", "w");
    auto* base = reinterpret_cast<uint8_t*>(GetModuleHandleW(nullptr));
    const size_t count = sizeof(patches) / sizeof(patches[0]);
    if (std::memcmp(base + patches[0].rva, expectedPrefix, sizeof(expectedPrefix)) != 0) {
        if (log) std::fprintf(log, "unexpected bytes at first patch, refusing\n"), std::fclose(log);
        return;
    }
    uint8_t* slots = nearPage(base, count * 16);
    if (!slots) {
        if (log) std::fprintf(log, "no trampoline page\n"), std::fclose(log);
        return;
    }
    for (size_t i = 0; i < count; ++i) {
        const Patch& p = patches[i];
        auto target = reinterpret_cast<uintptr_t>(GetProcAddress(self, p.name));
        if (p.size < 5 || !target) {
            ++(target ? skipped : failed);
            if (log) std::fprintf(log, "%s %s\n", target ? "skip" : "missing", p.name);
            continue;
        }
        uint8_t* slot = slots + i * 16;
        slot[0] = 0xFF; slot[1] = 0x25; std::memset(slot + 2, 0, 4); std::memcpy(slot + 6, &target, 8);
        uint8_t* at = base + p.rva;
        DWORD old;
        VirtualProtect(at, 5, PAGE_EXECUTE_READWRITE, &old);
        const int32_t rel = static_cast<int32_t>(slot - (at + 5));
        at[0] = 0xE9; std::memcpy(at + 1, &rel, 4);
        VirtualProtect(at, 5, old, &old);
        ++patched;
    }
    FlushInstructionCache(GetCurrentProcess(), nullptr, 0);
    if (log) std::fprintf(log, "patched %ld skipped %ld missing %ld of %zu\n", patched, skipped, failed, count), std::fclose(log);
}

BOOL WINAPI DllMain(HINSTANCE self, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) install(self);
    return TRUE;
}
