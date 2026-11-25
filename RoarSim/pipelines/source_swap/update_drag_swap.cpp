#include <windows.h>
#include <cstdint>
#include <cstdio>
#include <cstring>

struct Vector { float x; float y; float z; };
using SpeedFunction = float (__fastcall *)(void*);
using ForwardFunction = void (__fastcall *)(void*, Vector*);
using BodyInstanceFunction = void* (__fastcall *)(void*, std::uint64_t, bool);
using AddForceFunction = void (__fastcall *)(void*, const Vector&, bool, bool);

static volatile LONG invocations = 0;
static constexpr std::uintptr_t speedRva = 0x00b929b0;
static constexpr std::uintptr_t forwardRva = 0x0506c990;
static constexpr std::uintptr_t addForceRva = 0x05676b90;
static constexpr std::uint32_t updateDragRva = 0x00b9d220;
static constexpr std::uint8_t expected[] = {0x40, 0x53, 0x48, 0x83, 0xec};
static std::uintptr_t moduleBaseAddress = 0;

extern "C" __declspec(dllexport) LONG monza_swap_status() { return InterlockedCompareExchange(&invocations, 0, 0); }

extern "C" void __fastcall replacement(void* self, float) {
    const auto count = InterlockedIncrement(&invocations);
    if (count == 1 || count % 1024 == 0) {
        FILE* log = std::fopen("Z:\\Users\\ericle\\reverseROAR\\RoarSim\\pipelines\\source_swap\\build\\swap\\injection.log", "a");
        if (log) { std::fprintf(log, "invocations=%ld\n", count); std::fclose(log); }
    }
    if (!*reinterpret_cast<void**>(reinterpret_cast<std::uint8_t*>(self) + 0x1d0)) return;
    auto* primitive = *reinterpret_cast<void**>(reinterpret_cast<std::uint8_t*>(self) + 0xb8);
    if (!primitive) return;
    const float speed = reinterpret_cast<SpeedFunction>(moduleBaseAddress + speedRva)(self);
    if (!(speed > 1.0f || speed < -1.0f)) return;
    Vector forward{};
    reinterpret_cast<ForwardFunction>(moduleBaseAddress + forwardRva)(primitive, &forward);
    const float speedSquared = speed > 0.0f ? speed * speed : -speed * speed;
    const float area = *reinterpret_cast<float*>(reinterpret_cast<std::uint8_t*>(self) + 0x178)
        * *reinterpret_cast<float*>(reinterpret_cast<std::uint8_t*>(self) + 0x174);
    const float speedDrag = (speedSquared * 6.25e-7f)
        * *reinterpret_cast<float*>(reinterpret_cast<std::uint8_t*>(self) + 0x170);
    const float drag = area * speedDrag;
    *reinterpret_cast<float*>(reinterpret_cast<std::uint8_t*>(self) + 0x188) = drag;
    const Vector force{-forward.x * drag, -forward.y * drag, -forward.z * drag};
    auto** table = *reinterpret_cast<void***>(primitive);
    auto body = reinterpret_cast<BodyInstanceFunction>(table[0x6c8 / sizeof(void*)])(primitive, 0, true);
    reinterpret_cast<AddForceFunction>(moduleBaseAddress + addForceRva)(body, force, false, false);
}

static void install(HMODULE self) {
    auto* base = reinterpret_cast<std::uint8_t*>(GetModuleHandleW(nullptr));
    moduleBaseAddress = reinterpret_cast<std::uintptr_t>(base);
    auto* target = base + updateDragRva;
    FILE* log = std::fopen("Z:\\Users\\ericle\\reverseROAR\\RoarSim\\pipelines\\source_swap\\build\\swap\\injection.log", "w");
    if (std::memcmp(target, expected, sizeof(expected)) != 0) {
        if (log) { std::fprintf(log, "entry validation failed\n"); std::fclose(log); }
        return;
    }
    std::uint8_t* page = nullptr;
    const auto module = reinterpret_cast<std::uintptr_t>(base);
    for (std::uintptr_t at = module + 0x0b000000; at < module + 0x70000000; at += 0x10000) {
        page = static_cast<std::uint8_t*>(VirtualAlloc(reinterpret_cast<void*>(at), 16, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE));
        if (page) break;
    }
    if (!page) {
        if (log) { std::fprintf(log, "trampoline allocation failed\n"); std::fclose(log); }
        return;
    }
    auto address = reinterpret_cast<std::uintptr_t>(GetProcAddress(self, "replacement"));
    page[0] = 0xff; page[1] = 0x25; std::memset(page + 2, 0, 4); std::memcpy(page + 6, &address, 8);
    DWORD old = 0;
    if (!VirtualProtect(target, 5, PAGE_EXECUTE_READWRITE, &old)) {
        if (log) { std::fprintf(log, "protection change failed\n"); std::fclose(log); }
        return;
    }
    target[0] = 0xe9;
    const auto displacement = static_cast<std::int32_t>(page - (target + 5));
    std::memcpy(target + 1, &displacement, sizeof(displacement));
    DWORD ignored = 0;
    VirtualProtect(target, 5, old, &ignored);
    FlushInstructionCache(GetCurrentProcess(), target, 5);
    if (log) { std::fprintf(log, "installed update_drag rva=0x%x\n", updateDragRva); std::fclose(log); }
}

BOOL WINAPI DllMain(HINSTANCE self, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) install(self);
    if (reason == DLL_PROCESS_DETACH) {
        FILE* log = std::fopen("Z:\\Users\\ericle\\reverseROAR\\RoarSim\\pipelines\\source_swap\\build\\swap\\injection.log", "a");
        if (log) { std::fprintf(log, "invocations=%ld\n", monza_swap_status()); std::fclose(log); }
    }
    return TRUE;
}
