#include "sim.h"
#include "rvas.inc"

namespace monza {

std::vector<uint8_t> readFile(const char* path) {
    std::vector<uint8_t> data;
    FILE* file = std::fopen(path, "rb");
    if (!file) return data;
    std::fseek(file, 0, SEEK_END);
    data.resize(static_cast<size_t>(std::ftell(file)));
    std::fseek(file, 0, SEEK_SET);
    data.resize(std::fread(data.data(), 1, data.size(), file));
    std::fclose(file);
    return data;
}

bool ExeImage::load(const char* path) {
    HMODULE module = LoadLibraryExA(path, nullptr, DONT_RESOLVE_DLL_REFERENCES);
    if (!module) return false;
    base = reinterpret_cast<uint8_t*>(module);
    auto* nt = reinterpret_cast<IMAGE_NT_HEADERS64*>(base + reinterpret_cast<IMAGE_DOS_HEADER*>(base)->e_lfanew);
    if (reinterpret_cast<uintptr_t>(base) != nt->OptionalHeader.ImageBase) return std::fprintf(stderr, "exe loaded at unexpected base\n"), false;
    const auto& dir = nt->OptionalHeader.DataDirectory[IMAGE_DIRECTORY_ENTRY_IMPORT];
    for (auto* desc = reinterpret_cast<IMAGE_IMPORT_DESCRIPTOR*>(base + dir.VirtualAddress); desc->Name; ++desc) {
        const char* name = reinterpret_cast<const char*>(base + desc->Name);
        if (_strnicmp(name, "api-ms-win-crt", 14) && _stricmp(name, "ucrtbase.dll") && _stricmp(name, "vcruntime140.dll") && _stricmp(name, "kernel32.dll")) continue;
        HMODULE dependency = LoadLibraryA(name);
        auto* thunk = reinterpret_cast<IMAGE_THUNK_DATA64*>(base + desc->FirstThunk);
        auto* lookup = reinterpret_cast<IMAGE_THUNK_DATA64*>(base + (desc->OriginalFirstThunk ? desc->OriginalFirstThunk : desc->FirstThunk));
        for (; lookup->u1.AddressOfData; ++thunk, ++lookup) {
            if (lookup->u1.Ordinal & IMAGE_ORDINAL_FLAG64) continue;
            FARPROC proc = GetProcAddress(dependency, reinterpret_cast<IMAGE_IMPORT_BY_NAME*>(base + lookup->u1.AddressOfData)->Name);
            DWORD old;
            VirtualProtect(&thunk->u1.Function, 8, PAGE_READWRITE, &old);
            thunk->u1.Function = reinterpret_cast<ULONGLONG>(proc);
            VirtualProtect(&thunk->u1.Function, 8, old, &old);
        }
    }
    const auto& delay = nt->OptionalHeader.DataDirectory[IMAGE_DIRECTORY_ENTRY_DELAY_IMPORT];
    for (auto* desc = reinterpret_cast<uint32_t*>(base + delay.VirtualAddress); desc[1]; desc += 8) {
        const char* name = reinterpret_cast<const char*>(base + desc[1]);
        if (_strnicmp(name, "PhysX3", 6) && _strnicmp(name, "PxFoundation", 12) && _strnicmp(name, "PxPvdSDK", 8)) continue;
        HMODULE dependency = LoadLibraryA(name);
        if (!dependency || desc[0] != 1) return std::fprintf(stderr, "delay import load failed: %s\n", name), false;
        auto* thunk = reinterpret_cast<IMAGE_THUNK_DATA64*>(base + desc[3]);
        auto* lookup = reinterpret_cast<IMAGE_THUNK_DATA64*>(base + desc[4]);
        for (; lookup->u1.AddressOfData; ++thunk, ++lookup) {
            FARPROC proc = lookup->u1.Ordinal & IMAGE_ORDINAL_FLAG64
                ? GetProcAddress(dependency, MAKEINTRESOURCEA(IMAGE_ORDINAL64(lookup->u1.Ordinal)))
                : GetProcAddress(dependency, reinterpret_cast<IMAGE_IMPORT_BY_NAME*>(base + lookup->u1.AddressOfData)->Name);
            if (!proc) return std::fprintf(stderr, "delay import resolution failed: %s\n", name), false;
            DWORD old;
            if (!VirtualProtect(&thunk->u1.Function, 8, PAGE_READWRITE, &old)) return false;
            thunk->u1.Function = reinterpret_cast<ULONGLONG>(proc);
            VirtualProtect(&thunk->u1.Function, 8, old, &old);
        }
    }
    return true;
}

using InitVehicleSdkFn = bool (*)(PxPhysics&, PxSerializationRegistry*);
using SetBasisVectorsFn = void (*)(const PxVec3&, const PxVec3&);
using WheelsSimAllocateFn = PxVehicleWheelsSimData* (*)(PxU32);
using WheelsSimFreeFn = void (*)(PxVehicleWheelsSimData*);
using Drive4WAllocateFn = PxVehicleDrive4W* (*)(PxU32);
using Drive4WSetupFn = void (*)(PxVehicleDrive4W*, PxPhysics*, PxRigidDynamic*, const PxVehicleWheelsSimData&, const PxVehicleDriveSimData4W&, PxU32);
using Drive4WRestStateFn = void (*)(PxVehicleDrive4W*);
using SetTireShaderFn = void (*)(PxVehicleWheelsDynData*, PxVehicleComputeTireForce);
using SetTireShaderDataFn = void (*)(PxVehicleWheelsDynData*, PxU32, const void*);
using FrictionAllocateFn = PxVehicleDrivableSurfaceToTireFrictionPairs* (*)(PxU32, PxU32);
using FrictionSetupFn = void (*)(PxVehicleDrivableSurfaceToTireFrictionPairs*, PxU32, PxU32, const PxMaterial**, const PxVehicleDrivableSurfaceType*);
using FrictionSetPairFn = void (*)(PxVehicleDrivableSurfaceToTireFrictionPairs*, PxU32, PxU32, PxReal);
using GetTireDataFn = const PxVehicleTireData& (*)(const PxVehicleWheelsSimData*, PxU32);
using ForwardSpeedFn = PxReal (*)(const PxVehicleWheels*);
using RaycastsFn = void (*)(PxBatchQuery*, PxU32, PxVehicleWheels**, PxU32, PxRaycastQueryResult*, const bool*);
using UpdatesFn = void (*)(PxReal, const PxVec3&, const PxVehicleDrivableSurfaceToTireFrictionPairs&, PxU32, PxVehicleWheels**, PxVehicleWheelQueryResult*, PxVehicleConcurrentUpdateData*);
using SmoothFn = void (*)(const PxVehiclePadSmoothingData&, const PxFixedSizeLookupTable<8>&, const PxVehicleDrive4WRawInputData&, PxReal, bool, PxVehicleDrive4W&);
using UeTireForce = void (*)(const void*, PxF32, PxF32, PxF32, PxF32, PxF32, PxF32, PxF32, PxF32, PxF32, PxF32, PxF32, PxF32, PxF32&, PxF32&, PxF32&, PxF32&);
using UeForwardVector = void* (*)(const void*, float*);
using UeAtan2 = float (*)(float, float);
static UeTireForce ueTireForce = nullptr;

static void tireShader(const void* shaderData, const PxF32 tireFriction, const PxF32 longSlip, const PxF32 latSlip, const PxF32, const PxF32 wheelOmega,
                       const PxF32 wheelRadius, const PxF32 recipWheelRadius, const PxF32 restTireLoad, const PxF32 normalisedTireLoad, const PxF32 tireLoad,
                       const PxF32 gravity, const PxF32 recipGravity, PxF32& wheelTorque, PxF32& tireLongForceMag, PxF32& tireLatForceMag, PxF32& tireAlignMoment) {
    float torque = 0.0f, longForce = 0.0f, latForce = 0.0f, dummy = 0.0f;
    ueTireForce(shaderData, tireFriction, longSlip, latSlip, 0.0f, wheelOmega, wheelRadius, recipWheelRadius, restTireLoad, normalisedTireLoad, tireLoad,
                gravity, recipGravity, torque, longForce, latForce, dummy);
    wheelTorque = torque;
    tireLongForceMag = longForce;
    tireLatForceMag = latForce;
    (void)tireAlignMoment;
}

static constexpr uint32_t EPDF_SimpleCollision = 0x0001, EPDF_ComplexCollision = 0x0002, EPDF_CCD = 0x0004, EPDF_ContactNotify = 0x0008,
                          EPDF_ModifyContacts = 0x0020, EPDF_KinematicKinematicPairs = 0x0040;

static uint32_t collisionChannel(uint32_t word3) { return (word3 << 6) >> (32 - 5); }

static PxQueryHitType::Enum wheelRaycastPreFilter(PxFilterData suspension, PxFilterData hit, const void*, PxU32, PxHitFlags&) {
    if (suspension.word0 == hit.word0) return PxQueryHitType::eNONE;
    const PxU32 common = (suspension.word3 & 0xFFFFFF) & (hit.word3 & 0xFFFFFF);
    if (!(common & EPDF_SimpleCollision) && !(common & EPDF_ComplexCollision)) return PxQueryHitType::eNONE;
    return ((1u << collisionChannel(suspension.word3)) & hit.word1) ? PxQueryHitType::eBLOCK : PxQueryHitType::eNONE;
}

static PxFilterFlags simFilterShader(PxFilterObjectAttributes attributes0, PxFilterData filterData0, PxFilterObjectAttributes attributes1, PxFilterData filterData1,
                                     PxPairFlags& pairFlags, const void*, PxU32) {
    const bool k0 = PxFilterObjectIsKinematic(attributes0);
    const bool k1 = PxFilterObjectIsKinematic(attributes1);
    const PxU32 flags0 = filterData0.word3 & 0xFFFFFF;
    const PxU32 flags1 = filterData1.word3 & 0xFFFFFF;
    if (k0 && k1 && !(flags0 & EPDF_KinematicKinematicPairs) && !(flags1 & EPDF_KinematicKinematicPairs)) return PxFilterFlag::eSUPPRESS;
    const bool s0 = PxGetFilterObjectType(attributes0) == PxFilterObjectType::eRIGID_STATIC;
    const bool s1 = PxGetFilterObjectType(attributes1) == PxFilterObjectType::eRIGID_STATIC;
    if ((k0 || k1) && (s0 || s1)) return PxFilterFlag::eSUPPRESS;
    const PxU32 blockTo1 = (1u << collisionChannel(filterData1.word3)) & filterData0.word1;
    const PxU32 blockTo0 = (1u << collisionChannel(filterData0.word3)) & filterData1.word1;
    if (!(blockTo1 && blockTo0)) return PxFilterFlag::eSUPPRESS;
    pairFlags = PxPairFlag::eCONTACT_DEFAULT;
    if (!(k0 && k1) && ((flags0 & EPDF_CCD) || (flags1 & EPDF_CCD))) pairFlags |= PxPairFlag::eDETECT_CCD_CONTACT | PxPairFlag::eSOLVE_CONTACT;
    if ((flags0 & EPDF_ContactNotify) || (flags1 & EPDF_ContactNotify))
        pairFlags |= PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_PERSISTS | PxPairFlag::eNOTIFY_CONTACT_POINTS;
    if ((flags0 & EPDF_ModifyContacts) || (flags1 & EPDF_ModifyContacts)) pairFlags |= PxPairFlag::eMODIFY_CONTACTS;
    return PxFilterFlags();
}

static PxMaterial* materialWithFriction(PxPhysics& physics, float friction) {
    PxMaterial* materials[128];
    const PxU32 count = physics.getMaterials(materials, 128);
    for (PxU32 i = 0; i < count; ++i)
        if (materials[i]->getStaticFriction() == friction) return materials[i];
    for (PxU32 i = 0; i < count; ++i) std::fprintf(stderr, "material %u static %a\n", i, materials[i]->getStaticFriction());
    return nullptr;
}

bool Sim::create(const char* exePath, const char* scenePath, const char* setupPath, const char* frictionPath) {
    if (!exe.load(exePath)) return std::fprintf(stderr, "exe load failed\n"), false;
    ueTireForce = exe.at<UeTireForce>(rvaUeTireForce);
    foundation = PxCreateFoundation(PX_FOUNDATION_VERSION, allocator, errors);
    PxTolerancesScale scale;
    scale.length = 100.0f;
    scale.speed = 1000.0f;
    physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, scale, false, nullptr);
    if (!physics || !exe.at<InitVehicleSdkFn>(rvaInitVehicleSdk)(*physics, nullptr)) return std::fprintf(stderr, "physics init failed\n"), false;
    exe.at<SetBasisVectorsFn>(rvaSetBasisVectors)(PxVec3(0, 0, 1), PxVec3(1, 0, 0));
    dispatcher = PxDefaultCpuDispatcherCreate(0);
    PxSceneDesc desc(physics->getTolerancesScale());
    desc.gravity = PxVec3(0, 0, -980.0f);
    desc.cpuDispatcher = dispatcher;
    desc.filterShader = simFilterShader;
    desc.flags = PxSceneFlags(static_cast<PxU32>(0x121065));
    desc.bounceThresholdVelocity = 200.0f;
    desc.staticStructure = PxPruningStructureType::eDYNAMIC_AABB_TREE;
    scene = physics->createScene(desc);
    if (!scene) return std::fprintf(stderr, "scene creation failed\n"), false;
    registry = PxSerialization::createSerializationRegistry(*physics);
    const std::vector<uint8_t> sceneData = readFile(scenePath);
    sceneMemory = _aligned_malloc(sceneData.size(), PX_SERIAL_FILE_ALIGN);
    std::memcpy(sceneMemory, sceneData.data(), sceneData.size());
    PxCollection* collection = PxSerialization::createCollectionFromBinary(sceneMemory, *registry, nullptr);
    if (!collection) return std::fprintf(stderr, "scene deserialization failed\n"), false;
    for (PxU32 i = 0; i < collection->getNbObjects(); ++i)
        if (auto* dynamic = collection->getObject(i).is<PxRigidDynamic>())
            if (dynamic->getNbShapes() == 5 && std::fabs(dynamic->getMass() - 1845.0f) < 1.0f) actor = dynamic;
    if (!actor) return std::fprintf(stderr, "tesla actor not found\n"), false;
    scene->addCollection(*collection);

    const std::vector<uint8_t> setup = readFile(setupPath);
    uint32_t sizes[7];
    std::memcpy(sizes, setup.data(), sizeof(sizes));
    if (sizes[0] != sizeof(PxVehicleWheelsSimData) || sizes[1] != 1 || sizes[2] != sizeof(PxVehicleWheels4SimData) || sizes[4] != sizeof(PxVehicleAntiRollBarData) ||
        sizes[5] != sizeof(PxVehicleDriveSimData4W) || sizes[6] != PxVehicleTypes::eDRIVE4W)
        return std::fprintf(stderr, "setup layout mismatch\n"), false;
    const uint8_t* at = setup.data() + sizeof(sizes);
    PxVehicleWheelsSimData* wheels = exe.at<WheelsSimAllocateFn>(rvaWheelsSimAllocate)(4);
    PxVehicleWheels4SimData* wheels4 = wheels->mWheels4SimData;
    PxVehicleAntiRollBarData* antiRoll = wheels->mAntiRollBars;
    const PxU32 antiRollCapacity = wheels->mNbAntiRollBars4;
    std::memcpy(wheels, at, sizeof(PxVehicleWheelsSimData));
    at += sizeof(PxVehicleWheelsSimData);
    wheels->mWheels4SimData = wheels4;
    wheels->mAntiRollBars = antiRoll;
    if (wheels->mNbAntiRollBars4 != antiRollCapacity) return std::fprintf(stderr, "anti-roll capacity mismatch\n"), false;
    std::memcpy(wheels4, at, sizeof(PxVehicleWheels4SimData));
    at += sizeof(PxVehicleWheels4SimData);
    std::memcpy(antiRoll, at, sizes[3] * 2 * sizeof(PxVehicleAntiRollBarData));
    at += sizes[3] * 2 * sizeof(PxVehicleAntiRollBarData);
    PxVehicleDriveSimData4W drive;
    std::memcpy(&drive, at, sizeof(drive));
    vehicle = exe.at<Drive4WAllocateFn>(rvaDrive4WAllocate)(4);
    exe.at<Drive4WSetupFn>(rvaDrive4WSetup)(vehicle, physics, actor, *wheels, drive, 0);
    exe.at<Drive4WRestStateFn>(rvaDrive4WRestState)(vehicle);
    exe.at<WheelsSimFreeFn>(rvaWheelsSimFree)(wheels);
    vehicle->mDriveDynData.setUseAutoGears(true);
    exe.at<SetTireShaderFn>(rvaSetTireShader)(&vehicle->mWheelsDynData, tireShader);
    for (PxU32 i = 0; i < 4; ++i) exe.at<SetTireShaderDataFn>(rvaSetTireShaderData)(&vehicle->mWheelsDynData, i, &exe.at<GetTireDataFn>(rvaGetTireData)(&vehicle->mWheelsSimData, i));

    PxBatchQueryDesc query(4, 0, 0);
    query.queryMemory.userRaycastResultBuffer = raycastResults;
    query.queryMemory.userRaycastTouchBuffer = raycastTouches;
    query.queryMemory.raycastTouchBufferSize = 4;
    query.preFilterShader = wheelRaycastPreFilter;
    batch = scene->createBatchQuery(query);
    queryResults[0].nbWheelQueryResults = 4;
    queryResults[0].wheelQueryResults = wheelResults;

    PxMaterial* road = materialWithFriction(*physics, 0.7f);
    PxMaterial* wheel = physics->createMaterial(0.0f, 0.0f, 0.0f);
    if (!road || !wheel) return std::fprintf(stderr, "materials not found\n"), false;
    const PxMaterial* materials[2] = {road, wheel};
    PxVehicleDrivableSurfaceType types[2];
    types[0].mType = 0;
    types[1].mType = 1;
    frictionPairs = exe.at<FrictionAllocateFn>(rvaFrictionAllocate)(2, 2);
    exe.at<FrictionSetupFn>(rvaFrictionSetup)(frictionPairs, 2, 2, materials, types);
    FILE* friction = std::fopen(frictionPath, "r");
    if (!friction) return std::fprintf(stderr, "friction table missing\n"), false;
    char line[1024];
    std::fgets(line, sizeof(line), friction);
    for (PxU32 m = 0; m < 2 && std::fgets(line, sizeof(line), friction); ++m) {
        const char* pairs = std::strstr(line, " pairs ");
        if (!pairs) return std::fprintf(stderr, "friction parse failed\n"), false;
        char* next = nullptr;
        const float t0 = std::strtof(pairs + 7, &next);
        const float t1 = std::strtof(next, nullptr);
        exe.at<FrictionSetPairFn>(rvaFrictionSetPair)(frictionPairs, m, 0, t0);
        exe.at<FrictionSetPairFn>(rvaFrictionSetPair)(frictionPairs, m, 1, t1);
    }
    std::fclose(friction);
    collection->release();
    return true;
}

static float interpolate(float current, float target, float rise, float fall) {
    const float delta = target - current;
    const bool rising = ((delta > 0.0f) == (current > 0.0f)) || (delta != 0.0f && current == 0.0f);
    const float maximum = 0.05f * (rising ? rise : fall);
    return current + (delta < -maximum ? -maximum : delta < maximum ? delta : maximum);
}

void Sim::updateInputs(float steer, float throttle, float brake, bool handbrake) {
    inputs.steer = interpolate(inputs.steer, steer, 2.5f, 5.0f);
    inputs.throttle = interpolate(inputs.throttle, throttle, 6.0f, 10.0f);
    inputs.brake = interpolate(inputs.brake, std::fabs(brake), 6.0f, 10.0f);
    inputs.handbrake = interpolate(inputs.handbrake, handbrake ? 1.0f : 0.0f, 12.0f, 12.0f);
}

void Sim::raycasts() {
    PxVehicleWheels* vehicles[1] = {vehicle};
    exe.at<RaycastsFn>(rvaRaycasts)(batch, 1, vehicles, 4, raycastResults, nullptr);
}

void Sim::tickVehicle(float dt) {
    PxVehicleDrive4WRawInputData raw;
    raw.setAnalogAccel(inputs.throttle);
    raw.setAnalogSteer(inputs.steer);
    raw.setAnalogBrake(inputs.brake);
    raw.setAnalogHandbrake(inputs.handbrake);
    PxFixedSizeLookupTable<8> steerTable;
    const float keys[4][2] = {{0.0f, 1.0f}, {20.0f, 0.9f}, {60.0f, 0.8f}, {120.0f, 0.7f}};
    for (const auto& key : keys) steerTable.addPair(key[0] * 27.77777862548828f, key[1]);
    const PxVehiclePadSmoothingData smoothing = {{6.0f, 6.0f, 12.0f, 2.5f, 2.5f}, {10.0f, 10.0f, 12.0f, 5.0f, 5.0f}};
    exe.at<SmoothFn>(rvaSmooth)(smoothing, steerTable, raw, dt, false, *vehicle);
    updateDrag();
}

void Sim::updateDrag() {
    const float speed = forwardSpeed();
    if (!(speed > 1.0f || speed < -1.0f)) return;
    alignas(16) uint8_t fakeComponent[512] = {};
    std::memcpy(fakeComponent + 448, &component, sizeof(component));
    float forward[3] = {};
    exe.at<UeForwardVector>(rvaUeForwardVector)(fakeComponent, forward);
    const float speedSquared = speed > 0.0f ? speed * speed : -speed * speed;
    const float area = chassisHeight * chassisWidth;
    const float speedDrag = (speedSquared * 6.25e-7f) * dragCoefficient;
    const float drag = area * speedDrag;
    debugDrag = drag;
    actor->addForce(PxVec3(-forward[0] * drag, -forward[1] * drag, -forward[2] * drag), PxForceMode::eFORCE, true);
}

float Sim::forwardSpeed() const { return exe.at<ForwardSpeedFn>(rvaForwardSpeed)(vehicle); }

void Sim::vehicleUpdate(float dt) {
    PxVehicleWheels* vehicles[1] = {vehicle};
    exe.at<UpdatesFn>(rvaUpdates)(dt, scene->getGravity(), *frictionPairs, 1, vehicles, queryResults, nullptr);
}

void Sim::simulate(float dt, bool lastSubstep) {
    scene->simulate(dt);
    if (!lastSubstep) scene->setSceneQueryUpdateMode(PxSceneQueryUpdateMode::eBUILD_DISABLED_COMMIT_DISABLED);
    scene->fetchResults(true);
    if (!lastSubstep) scene->setSceneQueryUpdateMode(PxSceneQueryUpdateMode::eBUILD_ENABLED_COMMIT_ENABLED);
}

static PxVec3 rotate(const PxQuat& q, const PxVec3& v) {
    const PxVec3 u(q.x, q.y, q.z);
    const PxVec3 t = u.cross(v) + u.cross(v);
    return (t * q.w + v) + u.cross(t);
}

static bool within(const float* a, const float* b, int count, float sign, float tolerance) {
    for (int i = 0; i < count; ++i)
        if (std::fabs(a[i] - b[i] * sign) > tolerance) return false;
    return true;
}

static float fastAsin(float value) {
    const float halfPi = 1.5707963050f;
    const float x = std::fabs(value);
    const float root = std::sqrt(1.0f - x < 0.0f ? 0.0f : 1.0f - x);
    const float result = (((((((-0.0012624911f * x + 0.0066700901f) * x - 0.0170881256f) * x + 0.0308918810f) * x - 0.0501743046f) * x + 0.0889789874f) * x - 0.2145988016f) * x + halfPi) * root;
    return value >= 0.0f ? halfPi - result : result - halfPi;
}

static float normalizeAxis(float angle) {
    const float wound = std::fmod(angle, 360.0f);
    const float positive = wound < 0.0f ? wound + 360.0f : wound;
    return positive > 180.0f ? positive - 360.0f : positive;
}

static void quatToRotator(UeAtan2 atan2, const float* q, float* rotator) {
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    const float singularity = z * x - w * y;
    const float yawY = 2.f * (w * z + x * y);
    const float yawX = 1.f - 2.f * (y * y + z * z);
    const float radToDeg = 180.f / 3.1415926535897932f;
    const float yaw = atan2(yawY, yawX) * radToDeg;
    rotator[1] = yaw;
    if (singularity < -0.4999995f) {
        rotator[0] = -90.f;
        rotator[2] = normalizeAxis(-yaw - (2.f * atan2(x, w) * radToDeg));
    } else if (singularity > 0.4999995f) {
        rotator[0] = 90.f;
        rotator[2] = normalizeAxis(yaw - (2.f * atan2(x, w) * radToDeg));
    } else {
        rotator[0] = fastAsin(2.f * singularity) * radToDeg;
        rotator[2] = atan2(-2.f * (w * x + y * z), 1.f - 2.f * (x * x + y * y)) * radToDeg;
    }
}

static float vectorMod360(float x) {
    const float div = x / 360.f;
    const float whole = std::fabs(div) >= 8388608.f ? div : static_cast<float>(static_cast<int>(div));
    const float result = x - 360.f * whole;
    return result > 360.f ? 360.f : result < -360.f ? -360.f : result;
}

static void sinCos(float angle, float& sine, float& cosine) {
    const float pi = 3.1415926535897932f;
    const float quotient = static_cast<float>(std::lrintf(angle * (1.0f / (2.0f * pi))));
    const float wrapped = angle - (2.0f * pi) * quotient;
    const float reflected = (wrapped < 0.0f ? -pi : pi) - wrapped;
    const bool beyond = std::fabs(wrapped) > 0.5f * pi;
    const float x = beyond ? reflected : wrapped;
    const float sign = beyond ? -1.0f : 1.0f;
    const float x2 = x * x;
    const float s = ((((x2 * -2.3889859e-08f + 2.7525562e-06f) * x2 + -0.00019840874f) * x2 + 0.0083333310f) * x2 + -0.16666667f) * x2 + 1.0f;
    const float c = ((((x2 * -2.6051615e-07f + 2.4760495e-05f) * x2 + -0.0013888378f) * x2 + 0.041666638f) * x2 + -0.5f) * x2 + 1.0f;
    sine = s * x;
    cosine = c * sign;
}

static void rotatorToQuat(const float* rotator, float* q) {
    const float halfDegToRad = (3.1415926535897932f / 180.f) * 0.5f;
    float sp, cp, sy, cy, sr, cr;
    sinCos(vectorMod360(rotator[0]) * halfDegToRad, sp, cp);
    sinCos(vectorMod360(rotator[1]) * halfDegToRad, sy, cy);
    sinCos(vectorMod360(rotator[2]) * halfDegToRad, sr, cr);
    const float left[4] = {cr * (sp * sy), -(cr * (sp * cy)), cr * (cp * sy), cr * (cp * cy)};
    const float right[4] = {-(sr * (cp * cy)), -(sr * (cp * sy)), -(sr * (sp * cy)), sr * (sp * sy)};
    for (int i = 0; i < 4; ++i) q[i] = left[i] + right[i];
}

static void normalizeQuat(const float* q, float* out) {
    const __m128 v = _mm_loadu_ps(q);
    const __m128 squares = _mm_mul_ps(v, v);
    const __m128 pairs = _mm_add_ps(squares, _mm_shuffle_ps(squares, squares, _MM_SHUFFLE(1, 0, 3, 2)));
    const __m128 sum = _mm_add_ps(pairs, _mm_shuffle_ps(pairs, pairs, _MM_SHUFFLE(0, 3, 2, 1)));
    const __m128 half = _mm_set1_ps(0.5f);
    const __m128 sumHalf = _mm_mul_ps(sum, half);
    const __m128 x0 = _mm_rsqrt_ps(sum);
    const __m128 x1 = _mm_add_ps(_mm_mul_ps(x0, _mm_sub_ps(half, _mm_mul_ps(sumHalf, _mm_mul_ps(x0, x0)))), x0);
    const __m128 x2 = _mm_add_ps(_mm_mul_ps(x1, _mm_sub_ps(half, _mm_mul_ps(sumHalf, _mm_mul_ps(x1, x1)))), x1);
    const __m128 mask = _mm_cmpge_ps(sum, _mm_set1_ps(1.e-8f));
    const __m128 identity = _mm_set_ps(1.0f, 0.0f, 0.0f, 0.0f);
    _mm_storeu_ps(out, _mm_or_ps(_mm_and_ps(mask, _mm_mul_ps(x2, v)), _mm_andnot_ps(mask, identity)));
}

static float normalizeRotatorAxis(float angle) {
    const float wound = vectorMod360(angle);
    const float positive = wound >= 0.0f ? wound : wound + 360.0f;
    return positive > 180.0f ? positive - 360.0f : positive;
}

static void normalizeRotator(const float* rotator, float* out) {
    for (int i = 0; i < 3; ++i) out[i] = normalizeRotatorAxis(rotator[i]);
}

static bool rotatorsEqual(const float* a, const float* b) {
    for (int i = 0; i < 3; ++i)
        if (std::fabs(normalizeRotatorAxis(a[i] - b[i])) > 1e-4f) return false;
    return true;
}

static bool same(const float* a, const float* b, int count) {
    for (int i = 0; i < count; ++i)
        if (a[i] != b[i]) return false;
    return true;
}

static bool quatsEqual(const float* a, const float* b, float tolerance) {
    return within(a, b, 4, 1.0f, tolerance) || within(a, b, 4, -1.0f, tolerance);
}

static void quatMultiply(const float* a, const float* b, float* out) {
    const float swapA[4] = {b[3], b[2], b[1], b[0]}, swapB[4] = {b[2], b[3], b[0], b[1]}, swapC[4] = {b[1], b[0], b[3], b[2]};
    const float maskA[4] = {1.f, -1.f, 1.f, -1.f}, maskB[4] = {1.f, 1.f, -1.f, -1.f}, maskC[4] = {-1.f, 1.f, 1.f, -1.f};
    for (int i = 0; i < 4; ++i) {
        const float r0 = a[3] * b[i];
        const float r1 = (a[0] * swapA[i]) * maskA[i] + r0;
        const float r2 = (a[1] * swapB[i]) * maskB[i] + r1;
        out[i] = (a[2] * swapC[i]) * maskC[i] + r2;
    }
}

void Sim::initComponent(const float* captured) {
    const PxTransform pose = actor->getGlobalPose();
    const PxQuat inverse(-pose.q.x, -pose.q.y, -pose.q.z, pose.q.w);
    const PxVec3 offset = rotate(inverse, PxVec3(captured[4] - pose.p.x, captured[5] - pose.p.y, captured[6] - pose.p.z));
    const float inverseQuat[4] = {inverse.x, inverse.y, inverse.z, inverse.w};
    rootTranslation[0] = offset.x, rootTranslation[1] = offset.y, rootTranslation[2] = offset.z;
    quatMultiply(inverseQuat, captured, rootRotation);
    std::memcpy(component.rotation, captured, sizeof(component));
    std::memcpy(cachedQuat, component.rotation, sizeof(cachedQuat));
    quatToRotator(exe.at<UeAtan2>(rvaUeAtan2), component.rotation, relativeRotation);
    std::memcpy(cachedRotator, relativeRotation, sizeof(cachedRotator));
}

void Sim::syncComponent() {
    if (actor->isSleeping()) return;
    const UeAtan2 atan2 = exe.at<UeAtan2>(rvaUeAtan2);
    const PxTransform pose = actor->getGlobalPose();
    const PxVec3 target = rotate(pose.q, PxVec3(rootTranslation[0], rootTranslation[1], rootTranslation[2])) + pose.p;
    const float goal[3] = {target.x, target.y, target.z};
    const float actorQuat[4] = {pose.q.x, pose.q.y, pose.q.z, pose.q.w};
    alignas(16) float bodyQuat[4] = {};
    quatMultiply(actorQuat, rootRotation, bodyQuat);
    if (within(goal, component.translation, 3, 1.0f, 1e-4f) && quatsEqual(bodyQuat, component.rotation, 1e-4f)) return;
    float moveRotator[3] = {};
    alignas(16) float moveQuat[4] = {};
    quatToRotator(atan2, bodyQuat, moveRotator);
    rotatorToQuat(moveRotator, moveQuat);
    float end[3] = {};
    for (int i = 0; i < 3; ++i) end[i] = component.translation[i] + (goal[i] - component.translation[i]);
    const bool still = same(end, component.translation, 3);
    if (still && quatsEqual(moveQuat, component.rotation, 1.e-8f)) return;
    float newRotator[3] = {};
    if (same(cachedQuat, moveQuat, 4)) std::memcpy(newRotator, cachedRotator, sizeof(newRotator));
    else {
        alignas(16) float normalized[4] = {};
        normalizeQuat(moveQuat, normalized);
        quatToRotator(atan2, normalized, newRotator);
    }
    const bool diffLocation = !within(end, component.translation, 3, 1.0f, 1e-4f);
    const bool diffRotation = !rotatorsEqual(newRotator, relativeRotation);
    if (!diffLocation && !diffRotation) return;
    std::memcpy(component.translation, end, sizeof(end));
    if (diffRotation) {
        std::memcpy(relativeRotation, newRotator, sizeof(newRotator));
        if (!same(cachedRotator, newRotator, 3)) {
            normalizeRotator(newRotator, cachedRotator);
            rotatorToQuat(cachedRotator, cachedQuat);
        }
    }
    std::memcpy(component.rotation, cachedQuat, sizeof(cachedQuat));
}

void Sim::componentRotator(float* rotator) { quatToRotator(exe.at<UeAtan2>(rvaUeAtan2), component.rotation, rotator); }

}
