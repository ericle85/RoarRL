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

void stepCar(const BodyRefs& body, const Dy::Constraint& constraint, const void* constants, const Forces& forces, const PxVec3& gravity, float dt);

}
