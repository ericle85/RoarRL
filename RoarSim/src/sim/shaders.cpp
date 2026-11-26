#include "sim.h"

namespace monza {

static float tireSmoothing(float k) {
  return PxMin(1.0f, k - (k * 0.33333f) * k + (k * k) * (k * 0.037037f));
}

void tireShader(const void *shaderData, const PxF32 tireFriction,
                const PxF32 longSlip, const PxF32 latSlip, const PxF32,
                const PxF32, const PxF32 wheelRadius, const PxF32,
                const PxF32 restTireLoad, const PxF32 normalisedTireLoad,
                const PxF32 tireLoad, const PxF32 gravity,
                const PxF32 recipGravity, PxF32 &wheelTorque,
                PxF32 &tireLongForceMag, PxF32 &tireLatForceMag, PxF32 &) {
  wheelTorque = 0.0f;
  tireLongForceMag = 0.0f;
  tireLatForceMag = 0.0f;
  if (PxAbs(latSlip) <= 1.e-8f && PxAbs(longSlip) <= 1.e-8f)
    return;
  const auto &tireData = *static_cast<const PxVehicleTireData *>(shaderData);
  const PxF32 latStiff =
      restTireLoad * tireData.mLatStiffY *
      tireSmoothing(normalisedTireLoad * 3.0f / tireData.mLatStiffX);
  const PxF32 longStiff =
      tireData.mLongitudinalStiffnessPerUnitGravity * gravity;
  const PxF32 recipLongStiff =
      tireData.getRecipLongitudinalStiffnessPerUnitGravity() * recipGravity;
  const PxF32 effectiveSlip = PxTan(latSlip);
  const PxF32 lateral = latStiff * effectiveSlip;
  const PxF32 longitudinalSlip = longStiff * longSlip;
  const PxF32 k =
      PxSqrt(lateral * lateral + longitudinalSlip * longitudinalSlip) *
      (1.0f / (tireFriction * tireLoad));
  const PxF32 force = tireSmoothing(k);
  PxF32 nu = 1.0f;
  if (k <= 2.0f * PxPi) {
    const PxF32 ratio = latStiff * recipLongStiff;
    nu = 0.5f * (1.0f + ratio - (1.0f - ratio) * PxCos(k * 0.5f));
  }
  const PxF32 fzero =
      tireFriction * tireLoad /
      PxSqrt(longSlip * longSlip + nu * effectiveSlip * nu * effectiveSlip);
  const PxF32 longitudinal = longSlip * force * fzero;
  wheelTorque = -longitudinal * wheelRadius;
  tireLongForceMag = longitudinal;
  tireLatForceMag = -((nu * effectiveSlip) * force * fzero);
}

static constexpr uint32_t EPDF_SimpleCollision = 0x0001,
                          EPDF_ComplexCollision = 0x0002, EPDF_CCD = 0x0004,
                          EPDF_ContactNotify = 0x0008,
                          EPDF_ModifyContacts = 0x0020,
                          EPDF_KinematicKinematicPairs = 0x0040;

static uint32_t collisionChannel(uint32_t word3) {
  return (word3 << 6) >> (32 - 5);
}

PxQueryHitType::Enum wheelRaycastPreFilter(PxFilterData suspension,
                                           PxFilterData hit, const void *,
                                           PxU32, PxHitFlags &) {
  if (suspension.word0 == hit.word0)
    return PxQueryHitType::eNONE;
  const PxU32 common = (suspension.word3 & 0xFFFFFF) & (hit.word3 & 0xFFFFFF);
  if (!(common & EPDF_SimpleCollision) && !(common & EPDF_ComplexCollision))
    return PxQueryHitType::eNONE;
  return ((1u << collisionChannel(suspension.word3)) & hit.word1)
             ? PxQueryHitType::eBLOCK
             : PxQueryHitType::eNONE;
}

PxFilterFlags simFilterShader(PxFilterObjectAttributes attributes0,
                              PxFilterData filterData0,
                              PxFilterObjectAttributes attributes1,
                              PxFilterData filterData1, PxPairFlags &pairFlags,
                              const void *, PxU32) {
  const bool k0 = PxFilterObjectIsKinematic(attributes0);
  const bool k1 = PxFilterObjectIsKinematic(attributes1);
  const PxU32 flags0 = filterData0.word3 & 0xFFFFFF;
  const PxU32 flags1 = filterData1.word3 & 0xFFFFFF;
  if (k0 && k1 && !(flags0 & EPDF_KinematicKinematicPairs) &&
      !(flags1 & EPDF_KinematicKinematicPairs))
    return PxFilterFlag::eSUPPRESS;
  const bool s0 =
      PxGetFilterObjectType(attributes0) == PxFilterObjectType::eRIGID_STATIC;
  const bool s1 =
      PxGetFilterObjectType(attributes1) == PxFilterObjectType::eRIGID_STATIC;
  if ((k0 || k1) && (s0 || s1))
    return PxFilterFlag::eSUPPRESS;
  const PxU32 blockTo1 =
      (1u << collisionChannel(filterData1.word3)) & filterData0.word1;
  const PxU32 blockTo0 =
      (1u << collisionChannel(filterData0.word3)) & filterData1.word1;
  if (!(blockTo1 && blockTo0))
    return PxFilterFlag::eSUPPRESS;
  pairFlags = PxPairFlag::eCONTACT_DEFAULT;
  if (!(k0 && k1) && ((flags0 & EPDF_CCD) || (flags1 & EPDF_CCD)))
    pairFlags |= PxPairFlag::eDETECT_CCD_CONTACT | PxPairFlag::eSOLVE_CONTACT;
  if ((flags0 & EPDF_ContactNotify) || (flags1 & EPDF_ContactNotify))
    pairFlags |= PxPairFlag::eNOTIFY_TOUCH_FOUND |
                 PxPairFlag::eNOTIFY_TOUCH_PERSISTS |
                 PxPairFlag::eNOTIFY_CONTACT_POINTS;
  if ((flags0 & EPDF_ModifyContacts) || (flags1 & EPDF_ModifyContacts))
    pairFlags |= PxPairFlag::eMODIFY_CONTACTS;
  return PxFilterFlags();
}

} // namespace monza
