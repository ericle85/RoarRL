#include "step.h"

namespace physx { namespace Dy {
SolveBlockMethod* getSolveBlockTable();
SolveBlockMethod* getSolverConcludeBlockTable();
SolveWriteBackBlockMethod* getSolveWritebackBlockTable();
} }

namespace monza {

namespace {

struct Arena : PxConstraintAllocator {
    alignas(16) PxU8 memory[16384];
    PxU32 used = 0;
    PxU8* take(PxU32 size) {
        PxU8* at = memory + used;
        used += (size + 15) & ~15u;
        return used <= sizeof(memory) ? at : nullptr;
    }
    PxU8* reserveConstraintData(const PxU32 size) override { return take(size); }
    PxU8* reserveFrictionData(const PxU32 size) override { return take(size); }
};

PxSolverBodyData worldData() {
    PxSolverBodyData data;
    PxMemZero(&data, sizeof(data));
    data.invMass = 0;
    data.sqrtInvInertia = PxMat33(PxZero);
    data.nodeIndex = IG_INVALID_NODE;
    data.reportThreshold = PX_MAX_REAL;
    data.penBiasClamp = -PX_MAX_REAL;
    data.maxContactImpulse = PX_MAX_REAL;
    data.linearVelocity = data.angularVelocity = PxVec3(0.f);
    data.body2World = PxTransform(PxIdentity);
    data.lockFlags = 0;
    return data;
}

PxSolverBody worldBody() {
    PxSolverBody body;
    PxMemZero(&body, sizeof(body));
    body.solverProgress = MAX_PERMITTED_SOLVER_PROGRESS;
    body.maxSolverNormalProgress = MAX_PERMITTED_SOLVER_PROGRESS;
    body.maxSolverFrictionProgress = MAX_PERMITTED_SOLVER_PROGRESS;
    return body;
}

void solve(PxSolverConstraintDesc* descs, PxConstraintBatchHeader* headers, PxU32 headerCount, PxSolverBodyData* data, PxU32 positionIterations,
           PxU32 velocityIterations, PxSolverBody& body, Cm::SpatialVector& motion) {
    if (headerCount == 0) {
        motion.linear = body.linearVelocity;
        motion.angular = body.angularState;
        return;
    }
    Dy::ThresholdStreamElement thresholds[32];
    PxI32 thresholdPairs = 0;
    Dy::SolverContext cache;
    cache.solverBodyArray = data;
    cache.mThresholdStream = thresholds;
    cache.mThresholdStreamLength = 32;
    cache.mThresholdStreamIndex = 0;
    cache.writeBackIteration = false;
    const auto run = [&](Dy::SolveBlockMethod* table) {
        for (PxU32 i = 0; i < headerCount; ++i) table[headers[i].mConstraintType](descs + headers[i].mStartIndex, headers[i].mStride, cache);
    };
    for (PxU32 iteration = positionIterations; iteration > 0; --iteration) {
        cache.doFriction = iteration <= 3;
        run(iteration == 1 ? Dy::getSolverConcludeBlockTable() : Dy::getSolveBlockTable());
    }
    motion.linear = body.linearVelocity;
    motion.angular = body.angularState;
    for (PxU32 iteration = 1; iteration < velocityIterations; ++iteration) run(Dy::getSolveBlockTable());
    cache.writeBackIteration = true;
    cache.mSharedThresholdStream = thresholds;
    cache.mSharedThresholdStreamLength = 32;
    cache.mSharedOutThresholdPairs = &thresholdPairs;
    if (velocityIterations > 0) run(Dy::getSolveWritebackBlockTable());
}

}

void stepCar(const BodyRefs& body, const Dy::Constraint& constraint, const void* constants, const Forces& forces, const PxVec3& gravity, float dt) {
    PxsBodyCore& core = body.core;
    PxsRigidBody& rigid = body.rigid;
    const float invDt = 1.0f / dt;
    if (core.wakeCounter == 0.0f) {
        core.linearVelocity = PxVec3(0);
        core.angularVelocity = PxVec3(0);
        return;
    }
    if (forces.dirty) {
        core.linearVelocity += forces.linear * dt;
        core.angularVelocity += forces.angular * dt;
    }
    Dy::bodyCoreComputeUnconstrainedVelocity(gravity, dt, core.linearDamping, core.angularDamping, rigid.accelScale, core.maxLinearVelocitySq,
                                             core.maxAngularVelocitySq, core.linearVelocity, core.angularVelocity,
                                             !!(rigid.mInternalFlags & PxcRigidBody::eDISABLE_GRAVITY));
    PxSolverBodyData data[2] = {worldData(), {}};
    Dy::copyToSolverBodyData(core.linearVelocity, core.angularVelocity, core.inverseMass, core.inverseInertia, core.body2World, core.maxPenBias,
                             core.maxContactImpulse, body.nodeIndex, core.contactReportThreshold, data[1], core.lockFlags);
    PxSolverBody world = worldBody();
    PxSolverBody solverBody;
    PxMemZero(&solverBody, sizeof(solverBody));

    PxSolverConstraintDesc desc;
    PxMemZero(&desc, sizeof(desc));
    desc.bodyA = &solverBody;
    desc.bodyADataIndex = 1;
    desc.linkIndexA = PxSolverConstraintDesc::NO_LINK;
    desc.bodyB = &world;
    desc.bodyBDataIndex = 0;
    desc.linkIndexB = PxSolverConstraintDesc::NO_LINK;
    desc.constraint = reinterpret_cast<PxU8*>(const_cast<Dy::Constraint*>(&constraint));
    desc.constraintLengthOver16 = DY_SC_TYPE_RB_1D;

    Dy::SolverConstraintShaderPrepDesc shader;
    shader.constantBlock = constants;
    shader.constantBlockByteSize = constraint.constantBlockSize;
    shader.constraint = &constraint;
    shader.solverPrep = constraint.solverPrep;
    Dy::ConstraintWriteback writeback;
    writeback.initialize();
    PxSolverConstraintPrepDesc prep;
    prep.desc = &desc;
    prep.bodyFrame0 = core.body2World;
    prep.bodyFrame1 = PxTransform(PxIdentity);
    prep.data0 = &data[1];
    prep.data1 = &data[0];
    prep.body0 = &solverBody;
    prep.body1 = &world;
    prep.linBreakForce = constraint.linBreakForce;
    prep.angBreakForce = constraint.angBreakForce;
    prep.writeback = &writeback;
    prep.disablePreprocessing = !!(constraint.flags & PxConstraintFlag::eDISABLE_PREPROCESSING);
    prep.improvedSlerp = !!(constraint.flags & PxConstraintFlag::eIMPROVED_SLERP);
    prep.driveLimitsAreForces = !!(constraint.flags & PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES);
    prep.minResponseThreshold = constraint.minResponseThreshold;
    Arena arena;
    Dy::SetupSolverConstraint(shader, prep, arena, dt, invDt);

    PxConstraintBatchHeader header;
    header.mStartIndex = 0;
    header.mStride = 1;
    const PxU32 headerCount = Dy::getConstraintLength(desc) ? 1 : 0;
    if (headerCount) header.mConstraintType = *desc.constraint;
    Cm::SpatialVector motion;
    solve(&desc, &header, headerCount, data, core.solverIterationCounts & 0xff, core.solverIterationCounts >> 8, solverBody, motion);

    Dy::integrateCore(motion.linear, motion.angular, solverBody, data[1], dt);
    rigid.mLastTransform = core.body2World;
    core.body2World = data[1].body2World;
    core.linearVelocity = data[1].linearVelocity;
    core.angularVelocity = data[1].angularVelocity;
    Dy::sleepCheck(&rigid, dt, invDt, false, false, motion, false);
    core.wakeCounter = core.solverWakeCounter;
}

}
