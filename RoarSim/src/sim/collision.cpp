#include "collision.h"
#include "GuRaycastTests.h"

namespace monza {

namespace {

PxU32 encodeHalf(float value) {
  return Bp::encodeFloat(PxUnionCast<PxU32, PxF32>(value)) >> 1;
}

Encoded encodeInner(const PxBounds3 &bounds) {
  return {encodeHalf(bounds.minimum.x), encodeHalf(bounds.minimum.y),
          encodeHalf(bounds.minimum.z), encodeHalf(bounds.maximum.x),
          encodeHalf(bounds.maximum.y), encodeHalf(bounds.maximum.z)};
}

bool overlaps2D(const Encoded &init, const Encoded &test) {
  return PxI32(test.minY) <= PxI32(init.maxY) &&
         PxI32(test.minZ) <= PxI32(init.maxZ) &&
         PxI32(test.maxY) > PxI32(init.minY) &&
         PxI32(test.maxZ) > PxI32(init.minZ);
}

bool overlapsInner(const Encoded &actor, const Encoded &member) {
  if (member.minX >= actor.minX)
    return member.minX <= actor.maxX && overlaps2D(actor, member);
  return actor.minX <= member.maxX && overlaps2D(member, actor);
}

PxBounds3 inflate(const PxBounds3 &bounds, float distance) {
  const PxVec3 offset(distance);
  return PxBounds3(bounds.minimum - offset, bounds.maximum + offset);
}

const PxHitFlags suspensionHitFlags =
    PxHitFlag::ePOSITION | PxHitFlag::eNORMAL | PxHitFlag::eDISTANCE | PxHitFlag::eUV;

constexpr float rayTieDistance = 0.1f;

PxU16 pairUnitFlags(const PxShape &chassis, const PxShape &other) {
  PxPairFlags pairFlags;
  const PxFilterFlags filter = simFilterShader(
      PxFilterObjectType::eRIGID_DYNAMIC, chassis.getSimulationFilterData(),
      PxFilterObjectType::eRIGID_STATIC, other.getSimulationFilterData(),
      pairFlags, nullptr, 0);
  if (filter & (PxFilterFlag::eKILL | PxFilterFlag::eSUPPRESS))
    return 0;
  const bool disableResponse = !(pairFlags & PxPairFlag::eSOLVE_CONTACT);
  const bool changeable = pairFlags & PxPairFlag::eMODIFY_CONTACTS;
  PxU16 flags = PxcNpWorkUnitFlag::eDYNAMIC_BODY0;
  if (!disableResponse && !changeable)
    flags |= PxcNpWorkUnitFlag::eOUTPUT_CONSTRAINTS;
  if (pairFlags & PxPairFlag::eDETECT_DISCRETE_CONTACT)
    flags |= PxcNpWorkUnitFlag::eDETECT_DISCRETE_CONTACT;
  if (disableResponse)
    flags |= PxcNpWorkUnitFlag::eDISABLE_RESPONSE;
  if (pairFlags & PxPairFlag::eDETECT_CCD_CONTACT)
    flags |= PxcNpWorkUnitFlag::eDETECT_CCD_CONTACTS;
  if ((pairFlags & PxPairFlag::eNOTIFY_CONTACT_POINTS) || changeable)
    flags |= PxcNpWorkUnitFlag::eOUTPUT_CONTACTS;
  if (changeable)
    flags |= PxcNpWorkUnitFlag::eMODIFIABLE_CONTACT;
  return flags;
}

const PxsShapeCore &shapeCore(PxShape &shape) {
  return static_cast<NpShape &>(shape).getScbShape().getScShape().getCore();
}

} // namespace

void *HeapCallback::allocate(const size_t size, const char *, const int) {
  return physx::shdfnd::getAllocator().allocate(size, "collision", __FILE__,
                                                __LINE__);
}
void HeapCallback::deallocate(void *pointer) {
  physx::shdfnd::getAllocator().deallocate(pointer);
}

Collision::~Collision() {
  delete thread;
  delete dynamics;
}

bool Collision::init(Sim &sim) {
  PxsContext &physxContext = *static_cast<NpScene *>(sim.scene)
                                  ->getScene()
                                  .getScScene()
                                  .getLowLevelContext();
  context.mMeshContactMargin = physxContext.mMeshContactMargin;
  context.mToleranceLength = physxContext.mToleranceLength;
  context.mMaterialManager = physxContext.mMaterialManager;
  context.mNpMemBlockPool.init(16, 65536);
  thread = new PxcNpThreadContext(&context);
  thread->mPCM = false;
  thread->mContactCache = true;
  thread->mCreateAveragePoint = false;
  thread->mTransformCache = &transforms;
  dynamics = new Dy::ThreadContext(&context.mNpMemBlockPool);
  const Dy::Context &dyContext = *static_cast<NpScene *>(sim.scene)
                                      ->getScene()
                                      .getScScene()
                                      .getDynamicsContext();
  bounceThreshold = dyContext.getBounceThreshold();
  frictionOffsetThreshold = dyContext.getFrictionOffsetThreshold();
  correlationDistance = dyContext.getCorrelationDistance();
  maxBiasCoefficient = dyContext.getMaxBiasCoefficient();

  PxShape *carShapes[8];
  const PxU32 carCount = sim.actor->getShapes(carShapes, 8);
  const auto &wheels = sim.vehicle->mWheelsSimData;
  const auto wheelMask = [&](const PxShape &shape) {
    PxU32 mask = 0;
    if (shape.getFlags() & PxShapeFlag::eSCENE_QUERY_SHAPE) {
      for (PxU32 wheel = 0; wheel < 4; ++wheel) {
        PxHitFlags flags = suspensionHitFlags;
        if (wheelRaycastPreFilter(wheels.getSceneQueryFilterData(wheel),
                                  shape.getQueryFilterData(), nullptr, 0,
                                  flags) == PxQueryHitType::eBLOCK)
          mask |= 1u << wheel;
      }
    }
    return mask;
  };
  directRaycasts =
      sim.scene->getNbActors(PxActorTypeFlag::eRIGID_DYNAMIC) == 1 &&
      sim.scene->getNbArticulations() == 0 &&
      carCount == sim.actor->getNbShapes();
  for (PxU32 wheel = 0; wheel < 4; ++wheel)
    directRaycasts = directRaycasts && !wheels.getIsWheelDisabled(wheel);
  PxShape *chassisShape = nullptr;
  for (PxU32 i = 0; i < carCount; ++i) {
    directRaycasts = directRaycasts && !wheelMask(*carShapes[i]);
    if (carShapes[i]->getSimulationFilterData().word2 == 0x8bee) {
      chassis = i;
      chassisShape = carShapes[i];
    }
    car.push_back({&shapeCore(*carShapes[i])});
  }
  if (!chassisShape)
    return false;

  std::vector<PxActor *> actors(
      sim.scene->getNbActors(PxActorTypeFlag::eRIGID_STATIC));
  sim.scene->getActors(PxActorTypeFlag::eRIGID_STATIC, actors.data(),
                       PxU32(actors.size()));
  for (PxActor *actor : actors) {
    NpRigidStatic &rigid = static_cast<NpRigidStatic &>(*actor);
    const PxsRigidCore &rigidCore =
        rigid.getScbRigidStaticFast().getScStatic().getCore();
    PxShape *shapes[16];
    const PxU32 count = rigid.getShapes(shapes, 16);
    directRaycasts = directRaycasts && count == rigid.getNbShapes();
    for (PxU32 i = 0; i < count; ++i) {
      PxShape *shape = shapes[i];
      const PxsShapeCore &core = shapeCore(*shape);
      const PxGeometry &geometry = core.geometry.getGeometry();
      alignas(16) PxTransform pose;
      Cm::getStaticGlobalPoseAligned(rigidCore.body2World, core.transform,
                                     pose);
      if (directRaycasts) {
        const PxU32 mask = wheelMask(*shape);
        if (mask) {
          directRaycasts = rigid.getOwnerClient() == PX_DEFAULT_CLIENT &&
                           geometry.getType() != PxGeometryType::eHEIGHTFIELD;
          if (directRaycasts) {
            const Scb::Actor &scbActor = rigid.getScbRigidStaticFast();
            rayIndex[{size_t(&static_cast<NpShape *>(shape)->getScbShape()),
                      size_t(&scbActor)}] = PxU32(rayShapes.size());
            const PxBounds3 bounds = Gu::computeBounds(geometry, pose, false);
            const PxVec3 margin = (bounds.maximum - bounds.minimum) * 0.005f;
            rayShapes.push_back(
                {shape, &rigid, &geometry, pose,
                 {bounds.minimum - margin, bounds.maximum + margin}, mask});
          }
        }
      }
      if (!(shape->getFlags() & PxShapeFlag::eSIMULATION_SHAPE))
        continue;
      PxU32 element = 0xffffffff;
      Sc::ShapeIterator iterator(
          *rigid.getScbRigidStaticFast().getScStatic().getSim());
      for (Sc::ShapeSim *sim = iterator.getNext(); sim;
           sim = iterator.getNext())
        if (&sim->getCore().getCore() == &core)
          element = sim->getElementID();
      PxBounds3 bounds;
      Gu::computeBounds(bounds, geometry, pose, 0.0f, nullptr, 1.0f, true);
      track.push_back({&core, &rigidCore,
                       Bp::IntegerAABB(bounds, core.contactOffset),
                       encodeInner(inflate(bounds, core.contactOffset)),
                       pairUnitFlags(*chassisShape, *shape), element});
    }
  }
  std::sort(track.begin(), track.end(),
            [](const TrackShape &a, const TrackShape &b) {
              return a.element < b.element;
            });
  const PxU32 total = PxU32(car.size() + track.size());
  distances.resize(total);
  for (PxU32 i = 0; i < total; ++i) {
    transforms.initEntry(i);
    distances[i] = i < car.size() ? car[i].shape->contactOffset
                                  : track[i - car.size()].shape->contactOffset;
  }
  for (PxU32 i = 0; i < track.size(); ++i) {
    alignas(16) PxTransform pose;
    Cm::getStaticGlobalPoseAligned(track[i].rigid->body2World,
                                   track[i].shape->transform, pose);
    transforms.setTransformCache(pose, 0, PxU32(car.size()) + i);
  }
  thread->mContactDistance = distances.data();
  sim.scene->flushQueryUpdates();
  rayPruner = static_cast<NpScene *>(sim.scene)
                  ->getSceneQueryManagerFast()
                  .get(Sq::PruningIndex::eSTATIC)
                  .pruner();
  return true;
}

bool Collision::raycast(PxU32 wheel, const PxVec3 &start, const PxVec3 &dir,
                         float length, PxRaycastQueryResult &result) {
  const PxVec3 end = start + dir * length;
  const PxBounds3 segment(start.minimum(end), start.maximum(end));
  if (!segment.isInside(rayWindow)) {
    rayWindow = inflate(segment, 1000.0f);
    rayCandidates.clear();
    for (const RayShape &shape : rayShapes)
      if (shape.bounds.intersects(rayWindow))
        rayCandidates.push_back(&shape);
  }

  const auto &raycasts = Gu::getRaycastFuncTable();
  result.hasBlock = false;
  for (const RayShape *shape : rayCandidates) {
    if (!(shape->wheels & (1u << wheel)) || !shape->bounds.intersects(segment))
      continue;
    const PxGeometry &geometry = *shape->geometry;
    PxRaycastHit hit;
    if (!raycasts[geometry.getType()](geometry, shape->pose, start, dir,
                                     length, suspensionHitFlags, 1, &hit))
      continue;
    if (result.hasBlock) {
      if (PxAbs(hit.distance - result.block.distance) < rayTieDistance)
        return false;
      if (hit.distance > result.block.distance)
        continue;
    }
    hit.shape = shape->shape;
    hit.actor = shape->actor;
    result.block = hit;
    result.hasBlock = true;
  }
  result.nbTouches = 0;
  result.userData = nullptr;
  result.queryStatus = PxBatchQueryStatus::eSUCCESS;
  return true;
}

void Collision::raycastPruner(PxU32 wheel, const PxVec3 &start,
                              const PxVec3 &dir, float length,
                              PxRaycastQueryResult &result) const {
  struct Closest : Sq::PrunerCallback {
    const Collision &collision;
    const PxU32 bit;
    const PxVec3 &start, &dir;
    PxReal shrunk;
    PxRaycastQueryResult &result;
    Closest(const Collision &c, PxU32 wheel, const PxVec3 &s, const PxVec3 &d,
            PxReal length, PxRaycastQueryResult &r)
        : collision(c), bit(1u << wheel), start(s), dir(d), shrunk(length),
          result(r) {}
    PxAgain invoke(PxReal &distance, const Sq::PrunerPayload &payload) override {
      const auto found = collision.rayIndex.find({payload.data[0], payload.data[1]});
      if (found == collision.rayIndex.end())
        return true;
      const RayShape &shape = collision.rayShapes[found->second];
      if (!(shape.wheels & bit))
        return true;
      PxRaycastHit hit;
      if (!Gu::getRaycastFuncTable()[shape.geometry->getType()](
              *shape.geometry, shape.pose, start, dir, shrunk,
              suspensionHitFlags, 1, &hit) ||
          hit.distance > shrunk)
        return true;
      shrunk = distance = hit.distance;
      hit.shape = shape.shape;
      hit.actor = shape.actor;
      result.block = hit;
      result.hasBlock = true;
      return true;
    }
  } closest(*this, wheel, start, dir, length, result);
  result.hasBlock = false;
  rayPruner->raycast(start, dir, closest.shrunk, closest);
  result.nbTouches = 0;
  result.userData = nullptr;
  result.queryStatus = PxBatchQueryStatus::eSUCCESS;
}

void Sim::raycasts() {
  if (!port->directRaycasts)
    return raycastsPhysX();

  PxTransform mass = actor->getCMassLocalPose();
  mass.q = PxQuat(PxIdentity);
  const PxTransform chassis = actor->getGlobalPose().transform(mass);
  const auto &wheels = vehicle->mWheelsSimData;
  auto &dyn = *vehicle->mWheelsDynData.mWheels4DynData;
  auto &lines = reinterpret_cast<PxVehicleWheels4DynData::SuspLineRaycast &>(
      dyn.mQueryOrCachedHitResults);
  dyn.mRaycastResults = raycastResults;
  dyn.mSweepResults = nullptr;
  for (PxU32 i = 0; i < 4; ++i) {
    const auto &susp = wheels.getSuspensionData(i);
    const float radius = wheels.getWheelData(i).mRadius;
    const PxVec3 dir = chassis.rotate(wheels.getSuspTravelDirection(i));
    const PxVec3 start = chassis.transform(wheels.getWheelCentreOffset(i)) -
                         dir * (radius + susp.mMaxCompression);
    const float length =
        radius + susp.mMaxCompression + susp.mMaxDroop + radius + radius;
    lines.mStarts[i] = start;
    lines.mDirs[i] = dir;
    lines.mLengths[i] = length;
    if (!port->raycast(i, start, dir, length, raycastResults[i]))
      port->raycastPruner(i, start, dir, length, raycastResults[i]);
    raycastResults[i].touches = raycastTouches;
  }
}

void Collision::invalidate() {
  boundsValid = false;
  for (Pair &pair : pairs) {
    PxcNpWorkUnitClearCachedState(pair.unit);
    pair.cache = Gu::Cache();
    const PxsContactManagerOutput old = pair.output;
    PxMemZero(&pair.output, sizeof(pair.output));
    pair.output.nbPatches = old.nbPatches;
    if (pair.unit.flags & PxcNpWorkUnitFlag::eOUTPUT_CONSTRAINTS)
      pair.output.statusFlag |=
          PxsContactManagerStatusFlag::eREQUEST_CONSTRAINTS;
    pair.output.statusFlag |=
        old.statusFlag & (PxsContactManagerStatusFlag::eHAS_TOUCH |
                          PxsContactManagerStatusFlag::eHAS_NO_TOUCH);
    pair.output.statusFlag |= PxsContactManagerStatusFlag::eDIRTY_MANAGER;
  }
}

PxTransform Collision::shapePose(const PxsBodyCore &core,
                                 const PxTransform &body2World,
                                 PxU32 shape) const {
  alignas(16) PxTransform pose;
  if (core.mIdtBody2Actor)
    Cm::getStaticGlobalPoseAligned(body2World, car[shape].shape->transform,
                                   pose);
  else
    Cm::getDynamicGlobalPoseAligned(body2World, car[shape].shape->transform,
                                    core.getBody2Actor(), pose);
  return PxTransform(pose.p, pose.q);
}

bool Collision::updatePairs(std::vector<Pair> *dropped) {
  PxBounds3 aggregate = PxBounds3::empty();
  Encoded chassisInner = {};
  for (PxU32 i = 0; i < car.size(); ++i) {
    const PxBounds3 inflated =
        inflate(carBounds[i], car[i].shape->contactOffset);
    if (i == 0)
      aggregate = inflated;
    else
      aggregate = PxBounds3(inflated.minimum.minimum(aggregate.minimum),
                            inflated.maximum.maximum(aggregate.maximum));
    if (i == chassis)
      chassisInner = encodeInner(inflated);
  }
  const Bp::IntegerAABB aggregateTop(aggregate, 0.0f);
  if (!aggregate.isInside(window)) {
    window = inflate(aggregate, 1000.0f);
    const Bp::IntegerAABB windowTop(window, 0.0f);
    candidates.clear();
    for (PxU32 i = 0; i < track.size(); ++i)
      if (track[i].unitFlags && windowTop.intersects(track[i].top))
        candidates.push_back(i);
  }

  std::vector<Pair> next;
  next.reserve(pairs.size() + 4);
  size_t previous = 0;
  bool wake = false;
  const auto drop = [&](const Pair &pair) {
    if (dropped && pair.touching)
      dropped->push_back(pair);
    wake = wake || pair.touching || !pair.known;
  };
  for (const PxU32 i : candidates) {
    const TrackShape &shape = track[i];
    if (!aggregateTop.intersects(shape.top) ||
        !overlapsInner(shape.inner, chassisInner))
      continue;
    while (previous < pairs.size() && pairs[previous].track < i)
      drop(pairs[previous++]);
    if (previous < pairs.size() && pairs[previous].track == i) {
      next.push_back(pairs[previous++]);
      continue;
    }
    Pair pair;
    pair.track = i;
    PxMemZero(&pair.unit, sizeof(pair.unit));
    pair.unit.shapeCore0 = car[chassis].shape;
    pair.unit.shapeCore1 = shape.shape;
    pair.unit.rigidCore0 = body;
    pair.unit.rigidCore1 = shape.rigid;
    pair.unit.restDistance = 0.0f;
    pair.unit.dominance0 = 1;
    pair.unit.dominance1 = 1;
    pair.unit.geomType0 = PxU8(car[chassis].shape->geometry.getType());
    pair.unit.geomType1 = PxU8(shape.shape->geometry.getType());
    pair.unit.mTransformCache0 = chassis;
    pair.unit.mTransformCache1 = PxU32(car.size()) + i;
    pair.unit.flags = shape.unitFlags;
    pair.unit.mNpIndex = 0xffffffff;
    pair.cache = Gu::Cache();
    PxMemZero(&pair.output, sizeof(pair.output));
    if (shape.unitFlags & PxcNpWorkUnitFlag::eOUTPUT_CONSTRAINTS)
      pair.output.statusFlag |=
          PxsContactManagerStatusFlag::eREQUEST_CONSTRAINTS;
    pair.output.statusFlag |= PxsContactManagerStatusFlag::eDIRTY_MANAGER;
    next.push_back(pair);
  }
  while (previous < pairs.size())
    drop(pairs[previous++]);
  pairs.swap(next);
  return wake;
}

void Collision::collide(const PxsBodyCore &core) {
  body = &core;
  stepped = core.wakeCounter != 0.0f;
  if (!stepped) {
    pairs.clear();
    return;
  }
  context.mNpMemBlockPool.swapNpCacheStreams();
  context.mNpMemBlockPool.releaseContacts();
  thread->mContactBlockStream.reset();
  thread->mNpCacheStreamPair.reset();
  carBounds.resize(car.size());
  for (PxU32 i = 0; i < car.size(); ++i) {
    const PxTransform pose = shapePose(core, core.body2World, i);
    transforms.setTransformCache(pose, 0, i);
    if (!boundsValid)
      Gu::computeBounds(carBounds[i], car[i].shape->geometry.getGeometry(),
                        pose, 0.0f, nullptr, 1.0f, true);
  }
  boundsValid = true;
  ghosts.clear();
  wakeBeforeSolve = updatePairs(&ghosts);
  const auto narrow = [&](Pair &pair) {
    pair.output.prevPatches = pair.output.nbPatches;
    PxcDiscreteNarrowPhase(*thread, pair.unit, pair.cache, pair.output);
    const bool touching =
        pair.output.statusFlag & PxsContactManagerStatusFlag::eHAS_TOUCH;
    if (touching && !pair.touching)
      pair.unit.frictionPatchCount = 0;
    pair.wasTouching = pair.touching;
    pair.touching = touching;
    pair.known = true;
  };
  for (Pair &pair : pairs)
    narrow(pair);
  for (Pair &pair : ghosts)
    narrow(pair);
}

void Collision::finish(PxsBodyCore &core, const PxTransform &lastTransform) {
  if (!stepped)
    return;
  bool anyFast = false;
  for (PxU32 i = 0; i < car.size(); ++i) {
    const PxGeometry &geometry = car[i].shape->geometry.getGeometry();
    Gu::Vec3p endOrigin, endExtent;
    const PxReal threshold = Gu::computeBoundsWithCCDThreshold(
        endOrigin, endExtent, geometry, shapePose(core, core.body2World, i),
        nullptr);
    PxBounds3 bounds = PxBounds3::centerExtents(endOrigin, endExtent);
    const PxBounds3 startBounds =
        Gu::computeBounds(geometry, shapePose(core, lastTransform, i), true);
    const bool fast =
        (startBounds.getCenter() - endOrigin).magnitudeSquared() >=
        threshold * threshold;
    if (fast)
      bounds.include(startBounds);
    carBounds[i] = bounds;
    anyFast = anyFast || fast;
  }
  if (!anyFast)
    return;
  if (updatePairs(nullptr) && core.wakeCounter < wakeCounterReset)
    core.wakeCounter = wakeCounterReset;
  for (PxU32 i = 0; i < car.size(); ++i)
    Gu::computeBounds(carBounds[i], car[i].shape->geometry.getGeometry(),
                      shapePose(core, core.body2World, i), 0.0f, nullptr, 1.0f,
                      true);
}

bool Sim::initPort() {
  port = std::make_shared<Collision>();
  Collision &collision = *port;
  if (!collision.init(*this))
    return false;
  NpScene &npScene = *static_cast<NpScene *>(scene);
  npScene.getScene().updateLowLevelMaterial(
      static_cast<NpPhysics &>(scene->getPhysics())
          .getMaterialManager()
          .getMaterials());
  collision.scBody =
      &static_cast<NpRigidDynamic &>(*actor).getScbBodyFast().getScBody();
  collision.constraintInteractions =
      collision.scBody->getCore().numCountedInteractions;
  PxConstraint *constraint = nullptr;
  if (scene->getConstraints(&constraint, 1) != 1)
    return false;
  collision.scConstraint =
      &static_cast<NpConstraint *>(constraint)->getScbConstraint().getScConstraint();
  collision.gravity = scene->getGravity();
  return true;
}

void Sim::simulate(float dt, bool) {
  Collision &collision = *port;
  if (portStale)
    collision.invalidate();
  portStale = false;
  Sc::BodyCore &scBody = *collision.scBody;
  Sc::BodySim *bodySim = scBody.getSim();
  Forces forces;
  const Sc::SimStateData *state = scBody.getSimStateData(false);
  const bool accDirty = bodySim->readVelocityModFlag(Sc::VMF_ACC_DIRTY);
  if (accDirty && state) {
    forces.dirty = true;
    forces.linear = state->getVelocityModData()->getLinearVelModPerSec();
    forces.angular = state->getVelocityModData()->getAngularVelModPerSec();
  }
  bodySim->setForcesToDefaults(accDirty);
  PxsBodyCore &core = scBody.getCore();
  PxsRigidBody &rigid = bodySim->getLowLevelBody();
  if (core.wakeCounter == 0.0f && bodySim->isActive())
    bodySim->setActive(false);
  collision.peakImpulse = contacts.impulse;
  collision.collide(core);
  core.numCountedInteractions =
      collision.constraintInteractions + PxU32(collision.pairs.size());
  stepCar({core, rigid, bodySim->getNodeIndex().index()},
          collision.scConstraint->getSim()->getLowLevelConstraint(),
          collision.scConstraint->getPxConnector()->prepareData(), forces,
          collision.gravity, dt, &collision);
  collision.finish(core, rigid.mLastTransform);
  static_cast<NpRigidDynamic &>(*actor).getScbBodyFast().syncState();
  contacts.impulse = collision.peakImpulse;
}

} // namespace monza
