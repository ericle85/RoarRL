#include "collision.h"

namespace physx { namespace Dy {
SolveBlockMethod* getSolveBlockTable();
SolveBlockMethod* getSolverConcludeBlockTable();
SolveWriteBackBlockMethod* getSolveWritebackBlockTable();
} }

namespace monza {

namespace {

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

struct Group {
    PxU32 start, stride, contacts;
};

struct Compound {
    Group group;
    PxsContactManagerOutput original;
    PxU16* forceBufferList;
};

std::vector<Group> groupContacts(const std::vector<Pair*>& touching) {
    std::vector<Group> groups;
    if (touching.empty()) return groups;
    PxU32 start = 0, contactCount = touching[0]->output.nbContacts;
    for (PxU32 a = 1; a < touching.size(); ++a) {
        const PxU32 count = touching[a]->output.nbContacts;
        if (contactCount == 0) start = a;
        if (contactCount + count > Gu::ContactBuffer::MAX_CONTACTS) {
            if (contactCount > 0) groups.push_back({start, a - start, contactCount});
            contactCount = 0;
            start = a;
        }
        contactCount += count;
    }
    if (contactCount > 0) groups.push_back({start, PxU32(touching.size()) - start, contactCount});
    return groups;
}

PxU16* mergeContacts(Collision& collision, const std::vector<Pair*>& touching, const Group& group) {
    Dy::ThreadContext& thread = *collision.dynamics;
    Gu::ContactBuffer& buffer = thread.mContactBuffer;
    PxsMaterialInfo materialInfo[Gu::ContactBuffer::MAX_CONTACTS];
    PxU32 size = 0;
    for (PxU32 a = 0; a < group.stride; ++a) {
        PxsContactManagerOutput& output = touching[group.start + a]->output;
        PxContactStreamIterator iter(output.contactPatches, output.contactPoints, output.getInternalFaceIndice(), output.nbPatches, output.nbContacts);
        if (iter.forceNoResponse) continue;
        while (iter.hasNextPatch()) {
            iter.nextPatch();
            while (iter.hasNextContact()) {
                iter.nextContact();
                PxsMaterialInfo& info = materialInfo[size];
                Gu::ContactPoint& point = buffer.contacts[size++];
                point.dynamicFriction = iter.getDynamicFriction();
                point.staticFriction = iter.getStaticFriction();
                point.restitution = iter.getRestitution();
                point.internalFaceIndex1 = iter.getFaceIndex1();
                point.materialFlags = PxU8(iter.getMaterialFlags());
                point.maxImpulse = iter.getMaxImpulse();
                point.targetVel = iter.getTargetVel();
                point.normal = iter.getContactNormal();
                point.point = iter.getContactPoint();
                point.separation = iter.getSeparation();
                info.mMaterialIndex0 = iter.getMaterialIndex0();
                info.mMaterialIndex1 = iter.getMaterialIndex1();
            }
        }
    }
    const PxU32 origSize = size;
    Dy::ContactReduction<6> reduction(buffer.contacts, materialInfo, size);
    reduction.reduceContacts();
    PxU8 histo[Gu::ContactBuffer::MAX_CONTACTS];
    PxMemZero(histo, sizeof(histo));
    size = 0;
    for (PxU32 a = 0; a < reduction.mNumPatches; ++a) {
        Dy::ReducedContactPatch& patch = reduction.mPatches[a];
        for (PxU32 b = 0; b < patch.numContactPoints; ++b) {
            histo[patch.contactPoints[b]] = 1;
            ++size;
        }
    }
    PxU16* data = reinterpret_cast<PxU16*>(thread.mConstraintBlockStream.reserve(size * sizeof(PxU16), thread.mConstraintBlockManager));
    size = 0;
    for (PxU32 a = 0; a < origSize; ++a) {
        if (!histo[a]) continue;
        if (size != a) {
            buffer.contacts[size] = buffer.contacts[a];
            materialInfo[size] = materialInfo[a];
        }
        data[size] = Ps::to16(a);
        size++;
    }
    PxsContactManagerOutput& output = touching[group.start]->output;
    PxU16 compressedContactSize;
    physx::writeCompressedContact(buffer.contacts, size, nullptr, output.nbContacts, output.contactPatches, output.contactPoints, compressedContactSize,
                                  reinterpret_cast<PxReal*&>(output.contactForces), size * sizeof(PxReal), collision.context.mMaterialManager, false, false,
                                  materialInfo, output.nbPatches, 0, &thread.mConstraintBlockManager, &thread.mConstraintBlockStream, false);
    return data;
}

void scatterForces(const std::vector<Pair*>& touching, const Compound& compound) {
    PxsContactManagerOutput& merged = touching[compound.group.start]->output;
    const PxReal* contactForces = reinterpret_cast<PxReal*>(merged.contactForces);
    const PxU32 contactCount = merged.nbContacts;
    merged = compound.original;
    const PxcNpWorkUnit& lead = touching[compound.group.start]->unit;
    for (PxU32 a = 1; a < compound.group.stride; ++a) {
        touching[compound.group.start + a]->unit.frictionDataPtr = lead.frictionDataPtr;
        touching[compound.group.start + a]->unit.frictionPatchCount = lead.frictionPatchCount;
    }
    if (!contactForces) return;
    PxU32 currentContactIndex = 0, currentManagerIndex = compound.group.start, currentManagerContactIndex = 0;
    for (PxU32 a = 0; a < contactCount; ++a) {
        const PxU32 index = compound.forceBufferList[a];
        PxsContactManagerOutput* output = &touching[currentManagerIndex]->output;
        while (currentContactIndex < index || output->nbContacts == 0) {
            const PxU32 numToStep = PxMin(index - currentContactIndex, PxU32(output->nbContacts) - currentManagerContactIndex);
            currentContactIndex += numToStep;
            currentManagerContactIndex += numToStep;
            if (currentManagerContactIndex == output->nbContacts) {
                currentManagerIndex++;
                currentManagerContactIndex = 0;
                output = &touching[currentManagerIndex]->output;
            }
        }
        if (output->nbContacts > 0 && output->contactForces) output->contactForces[currentManagerContactIndex] = contactForces[a];
    }
}

PxVec3 pairImpulse(PxsContactManagerOutput& output) {
    PxVec3 sum(0);
    if (!output.contactForces) return sum;
    PxContactStreamIterator iter(output.contactPatches, output.contactPoints, output.getInternalFaceIndice(), output.nbPatches, output.nbContacts);
    PxU32 index = 0;
    while (iter.hasNextPatch()) {
        iter.nextPatch();
        while (iter.hasNextContact()) {
            iter.nextContact();
            sum += iter.getContactNormal() * output.contactForces[index++];
        }
    }
    return sum;
}

}

void stepCar(const BodyRefs& body, const Dy::Constraint& constraint, const void* constants, const Forces& forces, const PxVec3& gravity, float dt,
             Collision* collision) {
    PxsBodyCore& core = body.core;
    PxsRigidBody& rigid = body.rigid;
    const float invDt = 1.0f / dt;
    if (core.wakeCounter == 0.0f) {
        core.linearVelocity = PxVec3(0);
        core.angularVelocity = PxVec3(0);
        return;
    }
    if (collision && collision->wakeBeforeSolve && core.wakeCounter < wakeCounterReset) core.wakeCounter = wakeCounterReset;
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

    std::vector<Pair*> touching;
    if (collision) {
        for (std::vector<Pair>* list : {&collision->pairs, &collision->ghosts})
            for (Pair& pair : *list)
                if (pair.touching || pair.wasTouching) touching.push_back(&pair);
        std::sort(touching.begin(), touching.end(), [](const Pair* a, const Pair* b) { return a->track < b->track; });
    }
    const std::vector<Group> groups = groupContacts(touching);

    std::vector<PxSolverConstraintDesc> descs(1 + groups.size());
    for (PxSolverConstraintDesc& desc : descs) {
        PxMemZero(&desc, sizeof(desc));
        desc.bodyA = &solverBody;
        desc.bodyADataIndex = 1;
        desc.linkIndexA = PxSolverConstraintDesc::NO_LINK;
        desc.bodyB = &world;
        desc.bodyBDataIndex = 0;
        desc.linkIndexB = PxSolverConstraintDesc::NO_LINK;
    }
    descs[0].constraint = reinterpret_cast<PxU8*>(const_cast<Dy::Constraint*>(&constraint));
    descs[0].constraintLengthOver16 = DY_SC_TYPE_RB_1D;

    Dy::SolverConstraintShaderPrepDesc shader;
    shader.constantBlock = constants;
    shader.constantBlockByteSize = constraint.constantBlockSize;
    shader.constraint = &constraint;
    shader.solverPrep = constraint.solverPrep;
    Dy::ConstraintWriteback writeback;
    writeback.initialize();
    PxSolverConstraintPrepDesc prep;
    prep.desc = &descs[0];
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
    Arena local;
    Arena& constraintMemory = collision ? collision->constraints : local;
    constraintMemory.used = 0;
    Dy::SetupSolverConstraint(shader, prep, constraintMemory, dt, invDt);

    std::vector<Compound> compounds;
    if (collision) {
        Collision& c = *collision;
        c.dynamics->mConstraintBlockStream.reset();
        c.dynamics->mConstraintBlockManager.reset();
        Arena& frictionMemory = c.friction[c.frame++ & 1];
        frictionMemory.used = 0;
        for (const Group& group : groups)
            if (group.stride > 1) compounds.push_back({group, touching[group.start]->output, nullptr});
        for (Compound& compound : compounds) compound.forceBufferList = mergeContacts(c, touching, compound.group);
        struct SplitAllocator : PxConstraintAllocator {
            Arena& constraints;
            Arena& friction;
            SplitAllocator(Arena& a, Arena& b) : constraints(a), friction(b) {}
            PxU8* reserveConstraintData(const PxU32 size) override { return constraints.take(size); }
            PxU8* reserveFrictionData(const PxU32 size) override { return friction.take(size); }
        } allocator(constraintMemory, frictionMemory);
        const PxReal contactInvDt = PxMin(c.maxBiasCoefficient, invDt);
        for (PxU32 g = 0; g < groups.size(); ++g) {
            Pair& lead = *touching[groups[g].start];
            PxSolverConstraintDesc& desc = descs[1 + g];
            desc.constraint = reinterpret_cast<PxU8*>(&lead);
            desc.constraintLengthOver16 = DY_SC_TYPE_RB_CONTACT;
            PxSolverContactDesc blockDesc;
            blockDesc.data0 = &data[1];
            blockDesc.data1 = &data[0];
            blockDesc.bodyFrame0 = lead.unit.rigidCore0->body2World;
            blockDesc.bodyFrame1 = lead.unit.rigidCore1->body2World;
            blockDesc.shapeInteraction = nullptr;
            blockDesc.contactForces = lead.output.contactForces;
            blockDesc.desc = &desc;
            blockDesc.body0 = desc.bodyA;
            blockDesc.body1 = desc.bodyB;
            blockDesc.hasForceThresholds = !!(lead.unit.flags & PxcNpWorkUnitFlag::eFORCE_THRESHOLD);
            blockDesc.disableStrongFriction = !!(lead.unit.flags & PxcNpWorkUnitFlag::eDISABLE_STRONG_FRICTION);
            blockDesc.bodyState0 = PxSolverContactDesc::eDYNAMIC_BODY;
            blockDesc.bodyState1 = PxSolverContactDesc::eSTATIC_BODY;
            const PxReal dominance0 = lead.unit.dominance0 ? 1.f : 0.f;
            const PxReal dominance1 = lead.unit.dominance1 ? 1.f : 0.f;
            blockDesc.mInvMassScales.linear0 = blockDesc.mInvMassScales.angular0 = dominance0;
            blockDesc.mInvMassScales.linear1 = blockDesc.mInvMassScales.angular1 = dominance1;
            blockDesc.restDistance = lead.unit.restDistance;
            blockDesc.frictionPtr = lead.unit.frictionDataPtr;
            blockDesc.frictionCount = lead.unit.frictionPatchCount;
            blockDesc.maxCCDSeparation = PX_MAX_F32;
            Dy::createFinalizeSolverContacts(blockDesc, lead.output, *c.dynamics, contactInvDt, c.bounceThreshold, c.frictionOffsetThreshold,
                                             c.correlationDistance, allocator);
            desc.writeBackLengthOver4 = lead.output.nbContacts;
            desc.writeBack = lead.output.contactForces;
            lead.unit.frictionDataPtr = blockDesc.frictionPtr;
            lead.unit.frictionPatchCount = blockDesc.frictionCount;
        }
    }

    std::vector<PxConstraintBatchHeader> headers;
    for (PxU32 i = 0; i < descs.size(); ++i) {
        if (!Dy::getConstraintLength(descs[i])) continue;
        PxConstraintBatchHeader header;
        header.mStartIndex = i;
        header.mStride = 1;
        header.mConstraintType = *descs[i].constraint;
        headers.push_back(header);
    }
    Cm::SpatialVector motion;
    solve(descs.data(), headers.data(), PxU32(headers.size()), data, core.solverIterationCounts & 0xff, core.solverIterationCounts >> 8, solverBody, motion);

    if (collision) {
        for (const Compound& compound : compounds) scatterForces(touching, compound);
        for (Pair* pair : touching) {
            if (!(pair->unit.flags & PxcNpWorkUnitFlag::eOUTPUT_CONTACTS)) continue;
            const PxVec3 impulse = pairImpulse(pair->output);
            if (impulse.magnitudeSquared() > collision->peakImpulse.magnitudeSquared()) collision->peakImpulse = impulse;
        }
    }

    Dy::integrateCore(motion.linear, motion.angular, solverBody, data[1], dt);
    rigid.mLastTransform = core.body2World;
    core.body2World = data[1].body2World;
    core.linearVelocity = data[1].linearVelocity;
    core.angularVelocity = data[1].angularVelocity;
    Dy::sleepCheck(&rigid, dt, invDt, false, false, motion, false);
    core.wakeCounter = core.solverWakeCounter;
}

}
