#pragma once
#include "sim.h"
#define private public
#define protected public
#include "NpRigidDynamic.h"
#include "NpConstraint.h"
#include "ScBodySim.h"
#include "ScConstraintSim.h"
#include "PxsRigidBody.h"
#include "DyConstraintPrep.h"
#include "DyBodyCoreIntegrator.h"
#include "DySolverContext.h"
#include "DySolverBody.h"
#include "DyConstraintWriteBack.h"
#include "DyThresholdTable.h"
#include "DySolverCore.h"
#include "DySolverConstraintTypes.h"
#undef private
#undef protected

namespace monza {

struct Forces {
    PxVec3 linear = PxVec3(0), angular = PxVec3(0);
    bool dirty = false;
};

struct BodyRefs {
    PxsBodyCore& core;
    PxsRigidBody& rigid;
    PxU32 nodeIndex;
};

struct Arena : PxConstraintAllocator {
    alignas(16) PxU8 memory[65536];
    PxU32 used = 0;
    PxU8* take(PxU32 size) {
        PxU8* at = memory + used;
        used += (size + 15) & ~15u;
        return used <= sizeof(memory) ? at : nullptr;
    }
    PxU8* reserveConstraintData(const PxU32 size) override { return take(size); }
    PxU8* reserveFrictionData(const PxU32 size) override { return take(size); }
};

struct Collision;

void stepCar(const BodyRefs& body, const Dy::Constraint& constraint, const void* constants, const Forces& forces, const PxVec3& gravity, float dt,
             Collision* collision);

}
