bool physx::PxVehicleUpdate::updateStandalone4W(
    PxF32 dt, const PxVec3 &gravity,
    const PxVehicleDrivableSurfaceToTireFrictionPairs &frictionPairs,
    PxVehicleDrive4W &vehicle, PxVehicleWheelQueryResult &results) {
  const auto &wheels = vehicle.mWheelsSimData;
  if (gApplyForces || wheels.mNbWheels4 != 1 || wheels.mNbActiveWheels != 4 ||
      !VehicleSurfaceTypeHashTable::hasSmallTable(frictionPairs))
    return false;

  const auto &dyn = *vehicle.mWheelsDynData.mWheels4DynData;
  if (!dyn.mRaycastResults || dyn.mSweepResults)
    return false;

  for (PxU32 i = 0; i < 4; ++i) {
    const auto &ray = dyn.mRaycastResults[i];
    if (ray.nbTouches ||
        (ray.hasBlock &&
         (!ray.block.shape || !ray.block.actor ||
          ray.block.actor->getConcreteType() != PxConcreteType::eRIGID_STATIC)))
      return false;
  }

  const float magnitude = gravity.magnitude();
  if (!(dt > 0.0f && magnitude > 0.0f &&
        gThresholdForwardSpeedForWheelAngleIntegration > 0.0f))
    return false;

  updateDrive4W<true>(dt, gravity, magnitude, 1.0f / magnitude, frictionPairs,
                      &vehicle, &results, nullptr);
  return true;
}

namespace monza {

bool updateVehicle4W(
    float dt, const PxVec3 &gravity,
    const PxVehicleDrivableSurfaceToTireFrictionPairs &frictionPairs,
    PxVehicleDrive4W &vehicle, PxVehicleWheelQueryResult &results) {
  return PxVehicleUpdate::updateStandalone4W(dt, gravity, frictionPairs,
                                             vehicle, results);
}

}
