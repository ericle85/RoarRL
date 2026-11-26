#include "NpRigidDynamic.h"
#include "sim.h"

namespace monza {

const PxTransform monzaBodyPose(PxVec3(-0x1.bb9ep+14f, -0x1.32432ap+15f,
                                       0x1.9269d4p+7f),
                                PxQuat(0x1p-29f, -0x1.96ap-33f, -0x1.a367d2p-1f,
                                       0x1.25abfcp-1f));

void setBodyPose(PxRigidDynamic &actor, const PxTransform &bodyPose) {
  actor.setGlobalPose(bodyPose * actor.getCMassLocalPose().getInverse());
  static_cast<NpRigidDynamic &>(actor).getScbBodyFast().setBody2World(bodyPose,
                                                                      false);
}

static constexpr PxU32 carBodyId = 0x8bee;

static PxShape *convexShape(PxPhysics &physics, PxConvexMesh &mesh,
                            const PxVec3 &scale, const PxMaterial &material,
                            const PxVec3 &offset, float contactOffset,
                            const PxFilterData &simulation,
                            const PxFilterData &query) {
  PxShape *shape = physics.createShape(
      PxConvexMeshGeometry(&mesh, PxMeshScale(scale, PxQuat(PxIdentity))),
      material, true, PxShapeFlags(0xb));
  shape->setLocalPose(PxTransform(offset));
  shape->setContactOffset(contactOffset);
  shape->setRestOffset(0.0f);
  shape->setSimulationFilterData(simulation);
  shape->setQueryFilterData(query);
  return shape;
}

static PxConvexMesh *convexAsset(PxCollection &assets, PxSerialObjectId id) {
  PxBase *object = assets.find(id);
  return object ? object->is<PxConvexMesh>() : nullptr;
}

PxRigidDynamic *buildCar(PxPhysics &physics, PxScene &scene,
                         PxCollection &assets, const PxMaterial &material,
                         const PxTransform &bodyPose, PxU32 queryId) {
  PxConvexMesh *chassis = convexAsset(assets, 1);
  PxConvexMesh *wheel = convexAsset(assets, 2);
  if (!chassis || !wheel)
    return nullptr;
  PxRigidDynamic *car = physics.createRigidDynamic(PxTransform(PxIdentity));
  PxShape *bodyShape = convexShape(
      physics, *chassis, PxVec3(1.0f), material, PxVec3(0.0f), 0x1.45b542p-1f,
      PxFilterData(0, 0xfffe3eff, carBodyId, 0xc00008),
      PxFilterData(queryId, 0xfffe3eff, 0x10000, 0xc0000b));
  car->attachShape(*bodyShape);
  bodyShape->release();
  const PxVec3 wheelScale(0x1.27fff2p+0f, 1.0f, 0x1.27fffap+0f);
  const PxVec3 wheelOffsets[4] = {
      {0x1.43a5e4p+7f, -0x1.1bf7a6p+6f, 0x1.26861ep+5f},
      {0x1.43a5e4p+7f, 0x1.1bf7aap+6f, 0x1.268624p+5f},
      {-0x1.1547ecp+7f, -0x1.1bf7a6p+6f, 0x1.268624p+5f},
      {-0x1.1547ecp+7f, 0x1.1bf7aap+6f, 0x1.268648p+5f}};
  for (const PxVec3 &offset : wheelOffsets) {
    PxShape *shape =
        convexShape(physics, *wheel, wheelScale, material, offset, 2.0f,
                    PxFilterData(), PxFilterData(queryId, 0, 0, 0xc00003));
    car->attachShape(*shape);
    shape->release();
  }
  car->setMass(0x1.cd4p+10f);
  car->setMassSpaceInertiaTensor(
      PxVec3(0x1.7a2b9ep+22f, 0x1.af7bb8p+24f, 0x1.da7c1ep+24f));
  car->setCMassLocalPose(
      PxTransform(PxVec3(0x1.0ce208p+5f, -0x1.a120c4p-8f, 0x1.49a75p+5f)));
  car->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_CCD, true);
  car->setLinearDamping(0.0f);
  car->setAngularDamping(0.0f);
  car->setMaxAngularVelocity(0x1.f6a7a2p+5f);
  car->setSleepThreshold(0x1.8ffffep+5f);
  car->setStabilizationThreshold(0x1.8ffffep+4f);
  car->setWakeCounter(0x1.999998p-2f);
  car->setSolverIterationCounts(8, 1);
  car->setContactReportThreshold(PX_MAX_F32);
  car->setMaxDepenetrationVelocity(PX_MAX_F32);
  static_cast<NpRigidDynamic *>(car)->getScbBodyFast().setBody2World(bodyPose,
                                                                     false);
  PxAggregate *aggregate = physics.createAggregate(5, true);
  aggregate->addActor(*car);
  scene.addAggregate(*aggregate);
  return car;
}

} // namespace monza
