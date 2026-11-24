#include <windows.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <new>
#include <typeinfo>
#define private public
#define protected public
#include "PxPhysicsAPI.h"
#include "vehicle/PxVehicleSDK.h"
#include "vehicle/PxVehicleDrive4W.h"
#include "vehicle/PxVehicleUpdate.h"
#include "PxVehicleSuspWheelTire4.h"
#include "PxVehicleSuspLimitConstraintShader.h"
#undef private
#undef protected

#include "symbols.inc"

using namespace physx;

using UpdatesFn = void (*)(PxReal, const PxVec3&, const PxVehicleDrivableSurfaceToTireFrictionPairs&, PxU32, PxVehicleWheels**, PxVehicleWheelQueryResult*, PxVehicleConcurrentUpdateData*);
using RegistryFn = PxSerializationRegistry* (*)(PxPhysics&);
using CollectionFn = PxCollection* (*)(PxScene&);
using CompleteFn = void (*)(PxCollection&, PxSerializationRegistry&, const PxCollection*, bool);
using SerializeFn = bool (*)(PxOutputStream&, PxCollection&, PxSerializationRegistry&, const PxCollection*, bool);

static uint8_t* base = nullptr;
static FILE* records = nullptr;
static FILE* events = nullptr;
static uint32_t calls = 0;
static PxRigidDynamic* seen[16] = {};
static uint32_t seenCount = 0;
static const char* outDir = "Z:\\Users\\ericle\\reverseROAR\\opus_work\\build\\oracle\\";

template <typename F>
static F exe(uint32_t rva) { return reinterpret_cast<F>(base + rva); }

static void put(const void* data, size_t bytes) { std::fwrite(data, 1, bytes, records); }

template <typename T>
static void put(const T& value) { put(&value, sizeof(T)); }

struct FileStream : PxOutputStream {
    FILE* file;
    explicit FileStream(const char* path) : file(std::fopen(path, "wb")) {}
    ~FileStream() { if (file) std::fclose(file); }
    uint32_t write(const void* src, uint32_t count) override { return file ? static_cast<uint32_t>(std::fwrite(src, 1, count, file)) : 0; }
};

static void dumpScene(PxRigidDynamic* actor, uint32_t index) {
    PxScene* scene = actor->getScene();
    if (!scene) return;
    PxPhysics& physics = scene->getPhysics();
    char path[512];
    std::snprintf(path, sizeof(path), "%sscene_%u.bin", outDir, index);
    FileStream stream(path);
    PxSerializationRegistry* registry = exe<RegistryFn>(rvaCreateRegistry)(physics);
    PxCollection* collection = exe<CollectionFn>(rvaCreateCollection)(*scene);
    exe<CompleteFn>(rvaComplete)(*collection, *registry, nullptr, false);
    const bool ok = exe<SerializeFn>(rvaSerializeBinary)(stream, *collection, *registry, nullptr, false);
    const uint32_t objects = collection->getNbObjects();
    collection->release();
    registry->release();
    const PxTolerancesScale scale = physics.getTolerancesScale();
    const PxVec3 g = scene->getGravity();
    std::fprintf(events, "scene index=%u call=%u ok=%d objects=%u actor=%p flags=%#x bounce=%.9g frictionOffset=%.9g frictionType=%d broadphase=%d ccdPasses=%u gravity=%.9g,%.9g,%.9g length=%.9g speed=%.9g statics=%u dynamics=%u\n",
                 index, calls, ok, objects, static_cast<void*>(actor), static_cast<uint32_t>(scene->getFlags()), scene->getBounceThresholdVelocity(),
                 scene->getFrictionOffsetThreshold(), static_cast<int>(scene->getFrictionType()), static_cast<int>(scene->getBroadPhaseType()), scene->getCCDMaxPasses(),
                 g.x, g.y, g.z, scale.length, scale.speed,
                 scene->getNbActors(PxActorTypeFlag::eRIGID_STATIC), scene->getNbActors(PxActorTypeFlag::eRIGID_DYNAMIC));
    std::fflush(events);
}

static void dumpSetup(PxVehicleWheels* vehicle, uint32_t index) {
    char path[512];
    std::snprintf(path, sizeof(path), "%ssetup_%u.bin", outDir, index);
    FILE* file = std::fopen(path, "wb");
    if (!file) return;
    const PxVehicleWheelsSimData& sim = vehicle->mWheelsSimData;
    const uint32_t sizes[] = {sizeof(PxVehicleWheelsSimData), sim.mNbWheels4, sizeof(PxVehicleWheels4SimData), sim.mNbAntiRollBars4, sizeof(PxVehicleAntiRollBarData),
                              sizeof(PxVehicleDriveSimData4W), static_cast<uint32_t>(vehicle->getVehicleType())};
    std::fwrite(sizes, sizeof(sizes), 1, file);
    std::fwrite(&sim, sizeof(sim), 1, file);
    std::fwrite(sim.mWheels4SimData, sizeof(PxVehicleWheels4SimData), sim.mNbWheels4, file);
    std::fwrite(sim.mAntiRollBars, sizeof(PxVehicleAntiRollBarData), sim.mNbAntiRollBars4 * 2, file);
    if (vehicle->getVehicleType() == PxVehicleTypes::eDRIVE4W) std::fwrite(&static_cast<PxVehicleDrive4W*>(vehicle)->mDriveSimData, sizeof(PxVehicleDriveSimData4W), 1, file);
    std::fwrite(&vehicle->mWheelsDynData, sizeof(PxVehicleWheelsDynData), 1, file);
    std::fclose(file);
}

static void dumpFriction(const PxVehicleDrivableSurfaceToTireFrictionPairs& pairs, uint32_t index) {
    char path[512];
    std::snprintf(path, sizeof(path), "%sfriction_%u.txt", outDir, index);
    FILE* file = std::fopen(path, "w");
    if (!file) return;
    std::fprintf(file, "surfaces %u tires %u\n", pairs.mNbSurfaceTypes, pairs.mNbTireTypes);
    for (uint32_t m = 0; m < pairs.mNbSurfaceTypes; ++m) {
        const PxMaterial* material = pairs.mDrivableSurfaceMaterials[m];
        std::fprintf(file, "surface %u type %u material %p", m, pairs.mDrivableSurfaceTypes[m].mType, static_cast<const void*>(material));
        if (material)
            std::fprintf(file, " static %a dynamic %a restitution %a flags %u frictionCombine %d restitutionCombine %d",
                         material->getStaticFriction(), material->getDynamicFriction(), material->getRestitution(),
                         static_cast<uint32_t>(material->getFlags()), static_cast<int>(material->getFrictionCombineMode()), static_cast<int>(material->getRestitutionCombineMode()));
        std::fprintf(file, " pairs");
        for (uint32_t t = 0; t < pairs.mNbTireTypes; ++t) std::fprintf(file, " %a", pairs.mPairs[pairs.mNbTireTypes * m + t]);
        std::fprintf(file, "\n");
    }
    std::fclose(file);
}

static void record(uint32_t phase, PxReal dt, const PxVec3& g, PxU32 count, PxVehicleWheels** vehicles, const PxVehicleWheelQueryResult* results) {
    put<uint32_t>(0x5353'5a4d);
    put(calls);
    put(phase);
    put(dt);
    put(g);
    put(count);
    for (PxU32 v = 0; v < count; ++v) {
        PxVehicleWheels* vehicle = vehicles[v];
        PxRigidDynamic* actor = vehicle->getRigidDynamicActor();
        put(reinterpret_cast<uint64_t>(vehicle));
        put(static_cast<uint32_t>(vehicle->getVehicleType()));
        put(actor->getGlobalPose());
        put(actor->getLinearVelocity());
        put(actor->getAngularVelocity());
        const PxVehicleWheelsDynData& wheels = vehicle->mWheelsDynData;
        const uint32_t nb4 = wheels.mNbWheels4;
        put(nb4);
        put(wheels.mWheels4DynData, nb4 * sizeof(PxVehicleWheels4DynData));
        for (uint32_t i = 0; i < nb4; ++i) {
            const PxRaycastQueryResult* hits = wheels.mWheels4DynData[i].mRaycastResults;
            put<uint32_t>(hits ? 1 : 0);
            if (hits) put(hits, 4 * sizeof(PxRaycastQueryResult));
        }
        const bool drive = vehicle->getVehicleType() == PxVehicleTypes::eDRIVE4W;
        put<uint32_t>(drive ? sizeof(PxVehicleDriveDynData) : 0);
        if (drive) put(static_cast<PxVehicleDrive4W*>(vehicle)->mDriveDynData);
        float inputs[7] = {};
        const auto* calculator = reinterpret_cast<PxVehicleTireForceCalculator* const*>(&wheels.mTireForceCalculators);
        const void* const* shaderData = *calculator ? (*calculator)->mShaderData : nullptr;
        const uint8_t* wheel = shaderData ? static_cast<const uint8_t*>(shaderData[0]) : nullptr;
        const uint8_t* component = wheel ? *reinterpret_cast<const uint8_t* const*>(wheel + 176) : nullptr;
        if (component) std::memcpy(inputs, component + 556, sizeof(inputs));
        put(inputs);
        uint8_t transform[64] = {};
        const uint8_t* scene = component ? *reinterpret_cast<const uint8_t* const*>(component + 176) : nullptr;
        if (scene) std::memcpy(transform, scene + 448, 48), std::memcpy(transform + 48, scene + 320, 12);
        put(transform);
        float drag[4] = {};
        if (component) std::memcpy(drag, component + 368, 12), std::memcpy(drag + 3, component + 392, 4);
        put(drag);
        const uint32_t nbResults = results ? results[v].nbWheelQueryResults : 0;
        put(nbResults);
        if (nbResults && results[v].wheelQueryResults) put(results[v].wheelQueryResults, nbResults * sizeof(PxWheelQueryResult));
    }
}

static void wrapper(PxReal dt, const PxVec3& g, const PxVehicleDrivableSurfaceToTireFrictionPairs& pairs, PxU32 count, PxVehicleWheels** vehicles,
                    PxVehicleWheelQueryResult* results, PxVehicleConcurrentUpdateData* concurrent) {
    for (PxU32 v = 0; v < count; ++v) {
        PxRigidDynamic* actor = vehicles[v]->getRigidDynamicActor();
        bool known = false;
        for (uint32_t i = 0; i < seenCount; ++i) known = known || seen[i] == actor;
        if (!known && seenCount < 16) {
            seen[seenCount] = actor;
            dumpSetup(vehicles[v], seenCount);
            dumpFriction(pairs, seenCount);
            dumpScene(actor, seenCount++);
        }
    }
    record(0, dt, g, count, vehicles, results);
    exe<UpdatesFn>(rvaPxVehicleUpdates)(dt, g, pairs, count, vehicles, results, concurrent);
    record(1, dt, g, count, vehicles, results);
    if (++calls % 512 == 0) std::fflush(records);
}

static uint8_t* nearPage(size_t bytes) {
    for (uintptr_t at = reinterpret_cast<uintptr_t>(base) + 0x0C000000; at < reinterpret_cast<uintptr_t>(base) + 0x70000000; at += 0x10000) {
        void* page = VirtualAlloc(reinterpret_cast<void*>(at), bytes, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE);
        if (page) return static_cast<uint8_t*>(page);
    }
    return nullptr;
}

static void install() {
    base = reinterpret_cast<uint8_t*>(GetModuleHandleW(nullptr));
    char path[512];
    std::snprintf(path, sizeof(path), "%ssubsteps.bin", outDir);
    records = std::fopen(path, "wb");
    std::snprintf(path, sizeof(path), "%sevents.log", outDir);
    events = std::fopen(path, "w");
    if (!records || !events) return;
    uint8_t* slot = nearPage(16);
    if (!slot) { std::fprintf(events, "no trampoline page\n"); std::fflush(events); return; }
    const auto target = reinterpret_cast<uintptr_t>(&wrapper);
    slot[0] = 0xFF; slot[1] = 0x25; std::memset(slot + 2, 0, 4); std::memcpy(slot + 6, &target, 8);
    int patchedSites = 0;
    for (uint32_t site : callSites) {
        uint8_t* at = base + site;
        int32_t rel;
        std::memcpy(&rel, at + 1, 4);
        if (at[0] != 0xE8 || at + 5 + rel != base + rvaPxVehicleUpdates) {
            std::fprintf(events, "unexpected call site %#x\n", site);
            continue;
        }
        DWORD old;
        VirtualProtect(at, 5, PAGE_EXECUTE_READWRITE, &old);
        const int32_t newRel = static_cast<int32_t>(slot - (at + 5));
        std::memcpy(at + 1, &newRel, 4);
        VirtualProtect(at, 5, old, &old);
        ++patchedSites;
    }
    FlushInstructionCache(GetCurrentProcess(), nullptr, 0);
    std::fprintf(events, "patched %d of %zu call sites record=%zu wheels4=%zu drive=%zu raycast=%zu query=%zu\n", patchedSites, sizeof(callSites) / sizeof(callSites[0]),
                 sizeof(PxTransform), sizeof(PxVehicleWheels4DynData), sizeof(PxVehicleDriveDynData), sizeof(PxRaycastQueryResult), sizeof(PxWheelQueryResult));
    std::fflush(events);
}

BOOL WINAPI DllMain(HINSTANCE, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) install();
    if (reason == DLL_PROCESS_DETACH && records) std::fflush(records), std::fflush(events);
    return TRUE;
}
