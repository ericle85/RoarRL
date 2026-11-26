#include "collision.h"

namespace monza {

namespace {

PxU32 encodeHalf(float value) { return Bp::encodeFloat(PxUnionCast<PxU32, PxF32>(value)) >> 1; }

Encoded encodeInner(const PxBounds3& bounds) {
    return {encodeHalf(bounds.minimum.x), encodeHalf(bounds.minimum.y), encodeHalf(bounds.minimum.z),
            encodeHalf(bounds.maximum.x), encodeHalf(bounds.maximum.y), encodeHalf(bounds.maximum.z)};
}

bool overlaps2D(const Encoded& init, const Encoded& test) {
    return PxI32(test.minY) <= PxI32(init.maxY) && PxI32(test.minZ) <= PxI32(init.maxZ) && PxI32(test.maxY) > PxI32(init.minY) &&
           PxI32(test.maxZ) > PxI32(init.minZ);
}

bool overlapsInner(const Encoded& actor, const Encoded& member) {
    if (member.minX >= actor.minX) return member.minX <= actor.maxX && overlaps2D(actor, member);
    return actor.minX <= member.maxX && overlaps2D(member, actor);
}

PxBounds3 inflate(const PxBounds3& bounds, float distance) {
    const PxVec3 offset(distance);
    return PxBounds3(bounds.minimum - offset, bounds.maximum + offset);
}

PxU16 pairUnitFlags(const PxShape& chassis, const PxShape& other) {
    PxPairFlags pairFlags;
    const PxFilterFlags filter = simFilterShader(PxFilterObjectType::eRIGID_DYNAMIC, chassis.getSimulationFilterData(), PxFilterObjectType::eRIGID_STATIC,
                                                 other.getSimulationFilterData(), pairFlags, nullptr, 0);
    if (filter & (PxFilterFlag::eKILL | PxFilterFlag::eSUPPRESS)) return 0;
    const bool disableResponse = !(pairFlags & PxPairFlag::eSOLVE_CONTACT);
    const bool changeable = pairFlags & PxPairFlag::eMODIFY_CONTACTS;
    PxU16 flags = PxcNpWorkUnitFlag::eDYNAMIC_BODY0;
    if (!disableResponse && !changeable) flags |= PxcNpWorkUnitFlag::eOUTPUT_CONSTRAINTS;
    if (pairFlags & PxPairFlag::eDETECT_DISCRETE_CONTACT) flags |= PxcNpWorkUnitFlag::eDETECT_DISCRETE_CONTACT;
    if (disableResponse) flags |= PxcNpWorkUnitFlag::eDISABLE_RESPONSE;
    if (pairFlags & PxPairFlag::eDETECT_CCD_CONTACT) flags |= PxcNpWorkUnitFlag::eDETECT_CCD_CONTACTS;
    if ((pairFlags & PxPairFlag::eNOTIFY_CONTACT_POINTS) || changeable) flags |= PxcNpWorkUnitFlag::eOUTPUT_CONTACTS;
    if (changeable) flags |= PxcNpWorkUnitFlag::eMODIFIABLE_CONTACT;
    return flags;
}

const PxsShapeCore& shapeCore(PxShape& shape) { return static_cast<NpShape&>(shape).getScbShape().getScShape().getCore(); }

}

void* HeapCallback::allocate(const size_t size, const char*, const int) { return physx::shdfnd::getAllocator().allocate(size, "collision", __FILE__, __LINE__); }
void HeapCallback::deallocate(void* pointer) { physx::shdfnd::getAllocator().deallocate(pointer); }

Collision::~Collision() { delete thread; }

bool Collision::init(Sim& sim) {
    PxsContext& physxContext = *static_cast<NpScene*>(sim.scene)->getScene().getScScene().getLowLevelContext();
    context.mMeshContactMargin = physxContext.mMeshContactMargin;
    context.mToleranceLength = physxContext.mToleranceLength;
    context.mMaterialManager = physxContext.mMaterialManager;
    context.mNpMemBlockPool.init(16, 65536);
    thread = new PxcNpThreadContext(&context);
    thread->mPCM = false;
    thread->mContactCache = true;
    thread->mCreateAveragePoint = false;
    thread->mTransformCache = &transforms;

    PxShape* carShapes[8];
    const PxU32 carCount = sim.actor->getShapes(carShapes, 8);
    PxShape* chassisShape = nullptr;
    for (PxU32 i = 0; i < carCount; ++i) {
        if (carShapes[i]->getSimulationFilterData().word2 == 0x8bee) {
            chassis = i;
            chassisShape = carShapes[i];
        }
        car.push_back({&shapeCore(*carShapes[i])});
    }
    if (!chassisShape) return false;

    std::vector<PxActor*> actors(sim.scene->getNbActors(PxActorTypeFlag::eRIGID_STATIC));
    sim.scene->getActors(PxActorTypeFlag::eRIGID_STATIC, actors.data(), PxU32(actors.size()));
    for (PxActor* actor : actors) {
        NpRigidStatic& rigid = static_cast<NpRigidStatic&>(*actor);
        const PxsRigidCore& rigidCore = rigid.getScbRigidStaticFast().getScStatic().getCore();
        PxShape* shapes[16];
        const PxU32 count = rigid.getShapes(shapes, 16);
        for (PxU32 i = 0; i < count; ++i) {
            if (!(shapes[i]->getFlags() & PxShapeFlag::eSIMULATION_SHAPE)) continue;
            const PxsShapeCore& core = shapeCore(*shapes[i]);
            PxTransform pose;
            Cm::getStaticGlobalPoseAligned(rigidCore.body2World, core.transform, pose);
            PxBounds3 bounds;
            Gu::computeBounds(bounds, core.geometry.getGeometry(), pose, 0.0f, nullptr, 1.0f, true);
            track.push_back({&core, &rigidCore, Bp::IntegerAABB(bounds, core.contactOffset), encodeInner(inflate(bounds, core.contactOffset)),
                             pairUnitFlags(*chassisShape, *shapes[i])});
        }
    }
    const PxU32 total = PxU32(car.size() + track.size());
    distances.resize(total);
    for (PxU32 i = 0; i < total; ++i) {
        transforms.initEntry(i);
        distances[i] = i < car.size() ? car[i].shape->contactOffset : track[i - car.size()].shape->contactOffset;
    }
    for (PxU32 i = 0; i < track.size(); ++i) {
        PxTransform pose;
        Cm::getStaticGlobalPoseAligned(track[i].rigid->body2World, track[i].shape->transform, pose);
        transforms.setTransformCache(pose, 0, PxU32(car.size()) + i);
    }
    thread->mContactDistance = distances.data();
    return true;
}

void Collision::collide(const PxsBodyCore& body) {
    if (body.wakeCounter == 0.0f) {
        pairs.clear();
        return;
    }
    context.mNpMemBlockPool.swapNpCacheStreams();
    context.mNpMemBlockPool.releaseContacts();
    thread->mContactBlockStream.reset();
    thread->mNpCacheStreamPair.reset();

    PxBounds3 aggregate = PxBounds3::empty();
    Encoded chassisInner = {};
    for (PxU32 i = 0; i < car.size(); ++i) {
        PxTransform pose;
        if (body.mIdtBody2Actor) Cm::getStaticGlobalPoseAligned(body.body2World, car[i].shape->transform, pose);
        else Cm::getDynamicGlobalPoseAligned(body.body2World, car[i].shape->transform, body.getBody2Actor(), pose);
        transforms.setTransformCache(pose, 0, i);
        PxBounds3 bounds;
        Gu::computeBounds(bounds, car[i].shape->geometry.getGeometry(), pose, 0.0f, nullptr, 1.0f, true);
        const PxBounds3 inflated = inflate(bounds, car[i].shape->contactOffset);
        if (i == 0) aggregate = inflated;
        else aggregate = PxBounds3(inflated.minimum.minimum(aggregate.minimum), inflated.maximum.maximum(aggregate.maximum));
        if (i == chassis) chassisInner = encodeInner(inflated);
    }
    const Bp::IntegerAABB aggregateTop(aggregate, 0.0f);
    if (!aggregate.isInside(window)) {
        window = inflate(aggregate, 1000.0f);
        const Bp::IntegerAABB windowTop(window, 0.0f);
        candidates.clear();
        for (PxU32 i = 0; i < track.size(); ++i)
            if (track[i].unitFlags && windowTop.intersects(track[i].top)) candidates.push_back(i);
    }

    std::vector<Pair> next;
    next.reserve(pairs.size() + 4);
    size_t previous = 0;
    for (const PxU32 i : candidates) {
        const TrackShape& shape = track[i];
        if (!aggregateTop.intersects(shape.top) || !overlapsInner(shape.inner, chassisInner)) continue;
        while (previous < pairs.size() && pairs[previous].track < i) ++previous;
        if (previous < pairs.size() && pairs[previous].track == i) {
            next.push_back(pairs[previous]);
            continue;
        }
        Pair pair;
        pair.track = i;
        PxMemZero(&pair.unit, sizeof(pair.unit));
        pair.unit.shapeCore0 = car[chassis].shape;
        pair.unit.shapeCore1 = shape.shape;
        pair.unit.rigidCore0 = &body;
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
        if (shape.unitFlags & PxcNpWorkUnitFlag::eOUTPUT_CONSTRAINTS) pair.output.statusFlag |= PxsContactManagerStatusFlag::eREQUEST_CONSTRAINTS;
        pair.output.statusFlag |= PxsContactManagerStatusFlag::eDIRTY_MANAGER;
        next.push_back(pair);
    }
    pairs.swap(next);
    for (Pair& pair : pairs) {
        pair.output.prevPatches = pair.output.nbPatches;
        PxcDiscreteNarrowPhase(*thread, pair.unit, pair.cache, pair.output);
    }
}

}
