#pragma once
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
};

struct CarShape {
    const PxsShapeCore* shape;
};

struct Pair {
    PxU32 track;
    PxcNpWorkUnit unit;
    Gu::Cache cache;
    PxsContactManagerOutput output;
};

struct HeapCallback : Ps::VirtualAllocatorCallback {
    void* allocate(const size_t size, const char*, const int) override;
    void deallocate(void* pointer) override;
};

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
    PxBounds3 window = PxBounds3::empty();
    std::vector<PxU32> candidates;

    ~Collision();
    bool init(Sim& sim);
    void collide(const PxsBodyCore& body);
};

}
