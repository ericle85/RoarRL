#include <windows.h>
#include <cstdint>
#include <cstdio>
#include <cstring>

using UpdateSimulationFunction = void (__fastcall *)(void*, float);

static volatile LONG invocations = 0;
static std::uintptr_t moduleBaseAddress = 0;
static UpdateSimulationFunction originalUpdateSimulation = nullptr;
static constexpr std::uintptr_t updateSimulationRva = 0x00b9d480;
static constexpr std::size_t patchSize = 19;
static constexpr std::uint8_t expected[] = {0xf3, 0x0f, 0x11, 0x4c, 0x24, 0x10, 0x53, 0x48, 0x83, 0xec, 0x50};

extern "C" __declspec(dllexport) LONG monza_swap_status() { return InterlockedCompareExchange(&invocations, 0, 0); }

extern "C" void __fastcall replacement(void* self, float deltaTime) {
    const auto count = InterlockedIncrement(&invocations);
    if (count == 1 || count % 1024 == 0) {
        FILE* log = std::fopen("Z:\\Users\\ericle\\reverseROAR\\RoarSim\\pipelines\\source_swap\\build\\update_sim\\swap\\injection.log", "a");
        if (log) { std::fprintf(log, "invocations=%ld\\n", count); std::fclose(log); }
    }
    if (originalUpdateSimulation) originalUpdateSimulation(self, deltaTime);
}

static void writeAbsoluteJump(std::uint8_t* target, std::uintptr_t destination) {
    target[0] = 0xff;
    target[1] = 0x25;
    std::memset(target + 2, 0, 4);
    std::memcpy(target + 6, &destination, sizeof(destination));
}

static void install(HMODULE self) {
    auto* base = reinterpret_cast<std::uint8_t*>(GetModuleHandleW(nullptr));
    moduleBaseAddress = reinterpret_cast<std::uintptr_t>(base);
    auto* target = base + updateSimulationRva;
    FILE* log = std::fopen("Z:\\Users\\ericle\\reverseROAR\\RoarSim\\pipelines\\source_swap\\build\\update_sim\\swap\\injection.log", "w");
    if (std::memcmp(target, expected, sizeof(expected)) != 0) {
        if (log) { std::fprintf(log, "entry validation failed\\n"); std::fclose(log); }
        return;
    }
    auto* trampoline = static_cast<std::uint8_t*>(VirtualAlloc(nullptr, patchSize + 14, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE));
    if (!trampoline) {
        if (log) { std::fprintf(log, "trampoline allocation failed\\n"); std::fclose(log); }
        return;
    }
    std::memcpy(trampoline, target, patchSize);
    writeAbsoluteJump(trampoline + patchSize, reinterpret_cast<std::uintptr_t>(target + patchSize));
    originalUpdateSimulation = reinterpret_cast<UpdateSimulationFunction>(trampoline);
    DWORD old = 0;
    if (!VirtualProtect(target, patchSize, PAGE_EXECUTE_READWRITE, &old)) {
        if (log) { std::fprintf(log, "protection change failed\\n"); std::fclose(log); }
        return;
    }
    writeAbsoluteJump(target, reinterpret_cast<std::uintptr_t>(&replacement));
    std::memset(target + 14, 0x90, patchSize - 14);
    DWORD ignored = 0;
    VirtualProtect(target, patchSize, old, &ignored);
    FlushInstructionCache(GetCurrentProcess(), target, patchSize);
    if (log) { std::fprintf(log, "installed update_simulation_4w rva=0x%lx\\n", static_cast<unsigned long>(updateSimulationRva)); std::fclose(log); }
}

BOOL WINAPI DllMain(HINSTANCE self, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) install(self);
    if (reason == DLL_PROCESS_DETACH) {
        FILE* log = std::fopen("Z:\\Users\\ericle\\reverseROAR\\RoarSim\\pipelines\\source_swap\\build\\update_sim\\swap\\injection.log", "a");
        if (log) { std::fprintf(log, "invocations=%ld\\n", monza_swap_status()); std::fclose(log); }
    }
    return TRUE;
}
