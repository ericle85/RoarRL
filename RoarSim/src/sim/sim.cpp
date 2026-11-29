#include "extensions/PxCollectionExt.h"
#include "ue_math.h"

namespace monza {

std::vector<uint8_t> readFile(const char *path) {
  std::vector<uint8_t> data;
  FILE *file = std::fopen(path, "rb");
  if (!file)
    return data;
  std::fseek(file, 0, SEEK_END);
  data.resize(static_cast<size_t>(std::ftell(file)));
  std::fseek(file, 0, SEEK_SET);
  data.resize(std::fread(data.data(), 1, data.size(), file));
  std::fclose(file);
  return data;
}

static PxMaterial *materialWithFriction(PxCollection &collection,
                                        float friction) {
  for (PxU32 i = 0; i < collection.getNbObjects(); ++i) {
    PxMaterial *material = collection.getObject(i).is<PxMaterial>();
    if (material && material->getStaticFriction() == friction)
      return material;
  }
  return nullptr;
}

bool Sim::initScene(const char *trackPath) {
  static PxDefaultAllocator sharedAllocator;
  static PxDefaultErrorCallback sharedErrors;
  static PxFoundation *sharedFoundation =
      PxCreateFoundation(PX_FOUNDATION_VERSION, sharedAllocator, sharedErrors);
  static PxPhysics *sharedPhysics = [=]() {
    if (!sharedFoundation)
      return static_cast<PxPhysics *>(nullptr);
    PxTolerancesScale scale;
    scale.length = 100.0f;
    scale.speed = 1000.0f;
    PxPhysics *value = PxCreatePhysics(PX_PHYSICS_VERSION, *sharedFoundation,
                                       scale, false, nullptr);
    if (!value || !PxInitVehicleSDK(*value, nullptr))
      return static_cast<PxPhysics *>(nullptr);
    PxVehicleSetBasisVectors(PxVec3(0, 0, 1), PxVec3(1, 0, 0));
    return value;
  }();
  foundation = sharedFoundation;
  physics = sharedPhysics;
  if (!physics)
    return std::fprintf(stderr, "physics init failed\n"), false;
  dispatcher = PxDefaultCpuDispatcherCreate(0);
  PxSceneDesc desc(physics->getTolerancesScale());
  desc.gravity = PxVec3(0, 0, -980.0f);
  desc.cpuDispatcher = dispatcher;
  desc.filterShader = simFilterShader;
  desc.simulationEventCallback = &contacts;
  desc.flags = PxSceneFlags(static_cast<PxU32>(0x121065));
  desc.bounceThresholdVelocity = 200.0f;
  desc.staticStructure = PxPruningStructureType::eDYNAMIC_AABB_TREE;
  scene = physics->createScene(desc);
  if (!scene)
    return std::fprintf(stderr, "scene creation failed\n"), false;
  registry = PxSerialization::createSerializationRegistry(*physics);
  const std::vector<uint8_t> sceneData = readFile(trackPath);
  if (sceneData.empty() ||
      posix_memalign(&sceneMemory, PX_SERIAL_FILE_ALIGN, sceneData.size()) != 0)
    return false;
  std::memcpy(sceneMemory, sceneData.data(), sceneData.size());
  assets = PxSerialization::createCollectionFromBinary(sceneMemory, *registry,
                                                       nullptr);
  PxCollection *collection = assets;
  if (!collection)
    return std::fprintf(stderr, "scene deserialization failed\n"), false;
  scene->addCollection(*collection);
  return true;
}

bool Sim::initVehicle(const char *setupPath, const PxTransform &bodyPose,
                      PxMaterial *&road) {
  PxCollection *collection = assets;
  const std::vector<uint8_t> setup = readFile(setupPath);
  uint32_t sizes[7];
  if (setup.size() < sizeof(sizes))
    return false;
  std::memcpy(sizes, setup.data(), sizeof(sizes));
  if (sizes[0] != sizeof(PxVehicleWheelsSimData) || sizes[1] != 1 ||
      sizes[2] != sizeof(PxVehicleWheels4SimData) ||
      sizes[4] != sizeof(PxVehicleAntiRollBarData) ||
      sizes[5] != sizeof(PxVehicleDriveSimData4W) ||
      sizes[6] != PxVehicleTypes::eDRIVE4W)
    return std::fprintf(stderr, "setup layout mismatch\n"), false;
  const size_t fixedSize = sizeof(sizes) + sizeof(PxVehicleWheelsSimData) +
                           sizeof(PxVehicleWheels4SimData) +
                           sizeof(PxVehicleDriveSimData4W);
  if (setup.size() < fixedSize ||
      sizes[3] >
          (setup.size() - fixedSize) / (2 * sizeof(PxVehicleAntiRollBarData)))
    return false;
  const uint8_t *at = setup.data() + sizeof(sizes);
  PxVehicleWheelsSimData *wheels = PxVehicleWheelsSimData::allocate(4);
  PxVehicleWheels4SimData *wheels4 = wheels->mWheels4SimData;
  PxVehicleAntiRollBarData *antiRoll = wheels->mAntiRollBars;
  const PxU32 antiRollCapacity = wheels->mNbAntiRollBars4;
  std::memcpy(wheels, at, sizeof(PxVehicleWheelsSimData));
  at += sizeof(PxVehicleWheelsSimData);
  wheels->mWheels4SimData = wheels4;
  wheels->mAntiRollBars = antiRoll;
  if (wheels->mNbAntiRollBars4 != antiRollCapacity ||
      wheels->mNbActiveAntiRollBars > antiRollCapacity ||
      sizes[3] * 2 < antiRollCapacity)
    return std::fprintf(stderr, "anti-roll capacity mismatch\n"), false;
  std::memcpy(wheels4, at, sizeof(PxVehicleWheels4SimData));
  at += sizeof(PxVehicleWheels4SimData);
  std::memcpy(antiRoll, at,
              antiRollCapacity * sizeof(PxVehicleAntiRollBarData));
  at += sizes[3] * 2 * sizeof(PxVehicleAntiRollBarData);
  PxVehicleDriveSimData4W drive;
  std::memcpy(&drive, at, sizeof(drive));
  road = materialWithFriction(*collection, 0.7f);
  if (!road)
    return std::fprintf(stderr, "road material not found\n"), false;
  actor = buildCar(*physics, *scene, *collection, *road, bodyPose,
                   wheels->getSceneQueryFilterData(0).word0);
  if (!actor)
    return std::fprintf(stderr, "car assets not found\n"), false;
  contacts.car = actor;
  vehicle = PxVehicleDrive4W::allocate(4);
  vehicle->setup(physics, actor, *wheels, drive, 0);
  vehicle->setToRestState();
  wheels->free();
  vehicle->mDriveDynData.setUseAutoGears(true);
  vehicle->mWheelsDynData.setTireForceShaderFunction(tireShader);
  for (PxU32 i = 0; i < 4; ++i)
    vehicle->mWheelsDynData.setTireForceShaderData(
        i, &vehicle->mWheelsSimData.getTireData(i));
  return true;
}

void Sim::initQueries() {
  PxBatchQueryDesc query(4, 0, 0);
  query.queryMemory.userRaycastResultBuffer = raycastResults;
  query.queryMemory.userRaycastTouchBuffer = raycastTouches;
  query.queryMemory.raycastTouchBufferSize = 4;
  query.preFilterShader = wheelRaycastPreFilter;
  batch = scene->createBatchQuery(query);
  queryResults[0].nbWheelQueryResults = 4;
  queryResults[0].wheelQueryResults = wheelResults;
}

bool Sim::initFriction(const char *frictionPath, PxMaterial *road) {
  wheelMaterial = physics->createMaterial(0.0f, 0.0f, 0.0f);
  PxMaterial *wheel = wheelMaterial;
  if (!wheel)
    return std::fprintf(stderr, "materials not found\n"), false;
  const PxMaterial *materials[2] = {road, wheel};
  PxVehicleDrivableSurfaceType types[2];
  types[0].mType = 0;
  types[1].mType = 1;
  frictionPairs = PxVehicleDrivableSurfaceToTireFrictionPairs::allocate(2, 2);
  frictionPairs->setup(2, 2, materials, types);
  FILE *friction = std::fopen(frictionPath, "r");
  if (!friction)
    return std::fprintf(stderr, "friction table missing\n"), false;
  char line[1024];
  std::fgets(line, sizeof(line), friction);
  for (PxU32 m = 0; m < 2 && std::fgets(line, sizeof(line), friction); ++m) {
    const char *pairs = std::strstr(line, " pairs ");
    if (!pairs)
      return std::fprintf(stderr, "friction parse failed\n"), false;
    char *next = nullptr;
    const float t0 = std::strtof(pairs + 7, &next);
    const float t1 = std::strtof(next, nullptr);
    frictionPairs->setTypePairFriction(m, 0, t0);
    frictionPairs->setTypePairFriction(m, 1, t1);
  }
  std::fclose(friction);
  return true;
}

bool Sim::create(const char *trackPath, const char *setupPath,
                 const char *frictionPath, const PxTransform &bodyPose) {
  PxMaterial *road = nullptr;
  if (!initScene(trackPath) || !initVehicle(setupPath, bodyPose, road))
    return false;
  initQueries();
  return initFriction(frictionPath, road) && initPort();
}

Sim::~Sim() {
  port.reset();
  if (batch)
    batch->release();
  if (frictionPairs)
    frictionPairs->release();
  if (vehicle)
    vehicle->free();
  if (actor) {
    PxAggregate *aggregate = actor->getAggregate();
    actor->release();
    if (aggregate)
      aggregate->release();
  }
  if (scene)
    scene->release();
  if (assets) {
    PxCollectionExt::releaseObjects(*assets, true);
    assets->release();
  }
  if (wheelMaterial)
    wheelMaterial->release();
  if (registry)
    registry->release();
  if (dispatcher)
    dispatcher->release();
  std::free(sceneMemory);
}

void Sim::reset(const PxTransform &pose, const float *captured) {
  setBodyPose(*actor, pose);
  actor->setLinearVelocity(PxVec3(0));
  actor->setAngularVelocity(PxVec3(0));
  actor->clearForce();
  actor->clearTorque();
  vehicle->setToRestState();
  for (auto &wheel : wheelResults)
    wheel = {};
  vehicle->mDriveDynData.setUseAutoGears(true);
  inputs = {};
  lastReverse = false;
  appliedGear = 0;
  contacts.clear();
  debugDrag = 0.0f;
  portStale = true;
  initComponent(captured);
}

void PeakContactImpulse::onContact(const PxContactPairHeader &header,
                                   const PxContactPair *pairs, PxU32 count) {
  const float sign = header.actors[0] == car ? 1.0f : -1.0f;
  PxContactPairPoint points[64];
  for (PxU32 p = 0; p < count; ++p) {
    PxVec3 sum(0);
    const PxU32 n = pairs[p].extractContacts(points, 64);
    for (PxU32 i = 0; i < n; ++i)
      sum += points[i].impulse * sign;
    if (sum.magnitudeSquared() > impulse.magnitudeSquared())
      impulse = sum;
  }
}

int Sim::currentGear() const {
  const PxU32 gear = vehicle->mDriveDynData.getCurrentGear();
  return gear == PxVehicleGearsData::eREVERSE ? -1 : static_cast<int>(gear) - 1;
}

void Sim::processControl(bool reverse) {
  PxVehicleDriveDynData &drive = vehicle->mDriveDynData;
  if (lastReverse != reverse) {
    drive.setUseAutoGears(!reverse);
    const PxU32 target =
        reverse ? PxVehicleGearsData::eREVERSE : PxVehicleGearsData::eFIRST;
    if (drive.getTargetGear() != target)
      drive.forceGearChange(target);
  } else {
    drive.setUseAutoGears(true);
  }
  appliedGear = currentGear();
  lastReverse = appliedGear < 0;
}

static float interpolate(float current, float target, float rise, float fall) {
  const float delta = target - current;
  const bool rising = ((delta > 0.0f) == (current > 0.0f)) ||
                      (delta != 0.0f && current == 0.0f);
  const float maximum = 0.05f * (rising ? rise : fall);
  return current + (delta < -maximum  ? -maximum
                    : delta < maximum ? delta
                                      : maximum);
}

void Sim::updateInputs(float steer, float throttle, float brake,
                       bool handbrake) {
  inputs.steer = interpolate(inputs.steer, steer, 2.5f, 5.0f);
  inputs.throttle = interpolate(inputs.throttle, throttle, 6.0f, 10.0f);
  inputs.brake = interpolate(inputs.brake, std::fabs(brake), 6.0f, 10.0f);
  inputs.handbrake =
      interpolate(inputs.handbrake, handbrake ? 1.0f : 0.0f, 12.0f, 12.0f);
}

void Sim::raycastsPhysX() {
  PxVehicleWheels *vehicles[1] = {vehicle};
  PxVehicleSuspensionRaycasts(batch, 1, vehicles, 4, raycastResults, nullptr);
}

void Sim::tickVehicle(float dt) {
  PxVehicleDrive4WRawInputData raw;
  raw.setAnalogAccel(inputs.throttle);
  raw.setAnalogSteer(inputs.steer);
  raw.setAnalogBrake(inputs.brake);
  raw.setAnalogHandbrake(inputs.handbrake);
  PxFixedSizeLookupTable<8> steerTable;
  const float keys[4][2] = {
      {0.0f, 1.0f}, {20.0f, 0.9f}, {60.0f, 0.8f}, {120.0f, 0.7f}};
  for (const auto &key : keys)
    steerTable.addPair(key[0] * 27.77777862548828f, key[1]);
  const PxVehiclePadSmoothingData smoothing = {
      {6.0f, 6.0f, 12.0f, 2.5f, 2.5f}, {10.0f, 10.0f, 12.0f, 5.0f, 5.0f}};
  PxVehicleDrive4WSmoothAnalogRawInputsAndSetAnalogInputs(
      smoothing, steerTable, raw, dt, false, *vehicle);
  updateDrag();
}

void Sim::updateDrag() {
  const float speed = forwardSpeed();
  if (!(speed > 1.0f || speed < -1.0f))
    return;
  float forward[3] = {};
  ueForwardVector(component.rotation, forward);
  const float speedSquared = speed > 0.0f ? speed * speed : -speed * speed;
  const float area = chassisHeight * chassisWidth;
  const float speedDrag = (speedSquared * 6.25e-7f) * dragCoefficient;
  const float drag = area * speedDrag;
  debugDrag = drag;
  actor->addForce(
      PxVec3(-forward[0] * drag, -forward[1] * drag, -forward[2] * drag),
      PxForceMode::eFORCE, true);
}

float Sim::forwardSpeed() const { return vehicle->computeForwardSpeed(); }

bool updateVehicle4W(
    float dt, const PxVec3 &gravity,
    const PxVehicleDrivableSurfaceToTireFrictionPairs &frictionPairs,
    PxVehicleDrive4W &vehicle, PxVehicleWheelQueryResult &results);

void Sim::vehicleUpdate(float dt) {
  if (!updateVehicle4W(dt, scene->getGravity(), *frictionPairs, *vehicle,
                       queryResults[0]))
    vehicleUpdatePhysX(dt);
}

void Sim::vehicleUpdatePhysX(float dt) {
  PxVehicleWheels *vehicles[1] = {vehicle};
  PxVehicleUpdates(dt, scene->getGravity(), *frictionPairs, 1, vehicles,
                   queryResults, nullptr);
}

void Sim::simulatePhysX(float dt, bool lastSubstep) {
  scene->simulate(dt);
  if (!lastSubstep)
    scene->setSceneQueryUpdateMode(
        PxSceneQueryUpdateMode::eBUILD_DISABLED_COMMIT_DISABLED);
  scene->fetchResults(true);
  if (!lastSubstep)
    scene->setSceneQueryUpdateMode(
        PxSceneQueryUpdateMode::eBUILD_ENABLED_COMMIT_ENABLED);
}
} // namespace monza
