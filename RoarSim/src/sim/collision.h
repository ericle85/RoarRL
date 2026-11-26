#pragma once
#include <unordered_map>
#include "step.h"
#define private public
#define protected public
#include "PxcNpThreadContext.h"
#include "PxcNpWorkUnit.h"
#include "PxcNpBatch.h"
#include "PxsContactManagerState.h"
#include "PxsTransformCache.h"
#include "PxsMaterialManager.h"
#include "GuBounds.h"
#include "CmTransformUtils.h"
#include "BpBroadPhaseUpdate.h"
#include "NpShape.h"
#include "NpRigidStatic.h"
#include "PxsContext.h"
#include "NpScene.h"
#include "DyContext.h"
#include "DyThreadContext.h"
#include "DyContactPrep.h"
#include "DyContactReduction.h"
#include "PxcNpContactPrepShared.h"
#include "ScStaticSim.h"
#include "ScShapeSim.h"
#include "ScShapeIterator.h"
#include "NpPhysics.h"
#undef private
#undef protected

namespace monza {

struct Encoded {
    PxU32 minX, minY, minZ, maxX, maxY, maxZ;
};

struct TrackShape {
    const PxsShapeCore* shape;
    const PxsRigidCore* rigid;
    Bp::IntegerAABB top;
    Encoded inner;
    PxU16 unitFlags;
    PxU32 element;
};

struct CarShape {
    const PxsShapeCore* shape;
};

struct RayShape {
    PxShape* shape;
    PxRigidActor* actor;
    const PxGeometry* geometry;
    PxTransform pose;
    PxBounds3 bounds;
    PxU32 wheels;
};

struct Pair {
    PxU32 track;
    PxcNpWorkUnit unit;
    Gu::Cache cache;
    PxsContactManagerOutput output;
    bool touching = false;
    bool wasTouching = false;
    bool known = false;
};

struct HeapCallback : Ps::VirtualAllocatorCallback {
    void* allocate(const size_t size, const char*, const int) override;
    void deallocate(void* pointer) override;
};

constexpr PxReal wakeCounterReset = 20.0f * 0.02f;

struct Collision {
    HeapCallback heap;
    PxcNpContext context;
    PxcNpThreadContext* thread = nullptr;
    PxsTransformCache transforms{heap};
    std::vector<PxReal> distances;
    std::vector<TrackShape> track;
    std::vector<CarShape> car;
    PxU32 chassis = 0;
    std::vector<Pair> pairs;
    std::vector<Pair> ghosts;
    PxBounds3 window = PxBounds3::empty();
    std::vector<PxU32> candidates;
    bool directRaycasts = false;
    std::vector<RayShape> rayShapes;
    std::unordered_map<size_t, PxU32> rayIndex;
    const Sq::Pruner* rayPruner = nullptr;
    PxBounds3 rayWindow = PxBounds3::empty();
    std::vector<const RayShape*> rayCandidates;
    Dy::ThreadContext* dynamics = nullptr;
    Arena friction[2];
    Arena constraints;
    PxU32 frame = 0;
    PxReal bounceThreshold = 0, frictionOffsetThreshold = 0, correlationDistance = 0, maxBiasCoefficient = 0;
    PxVec3 peakImpulse = PxVec3(0);
    std::vector<PxBounds3> carBounds;
    bool boundsValid = false;
    bool stepped = false;
    bool wakeBeforeSolve = false;
    const PxsBodyCore* body = nullptr;
    Sc::BodyCore* scBody = nullptr;
    Sc::ConstraintCore* scConstraint = nullptr;
    PxU32 constraintInteractions = 0;
    PxVec3 gravity = PxVec3(0);

    ~Collision();
    bool init(Sim& sim);
    bool raycast(PxU32 wheel, const PxVec3& start, const PxVec3& dir, float length, PxRaycastQueryResult& result);
    void raycastPruner(PxU32 wheel, const PxVec3& start, const PxVec3& dir, float length, PxRaycastQueryResult& result) const;
    void collide(const PxsBodyCore& core);
    void finish(PxsBodyCore& core, const PxTransform& lastTransform);
    void invalidate();
    PxTransform shapePose(const PxsBodyCore& core, const PxTransform& body2World, PxU32 shape) const;
    bool updatePairs(std::vector<Pair>* dropped);
};

}
