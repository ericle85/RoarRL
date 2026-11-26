#include "ue_math.h"

namespace monza {

static void updateBone(const PxTransform &pose, const UeTransform &component,
                       float *boneRotation, float *boneTranslation) {
  alignas(16) float normalizedComponent[4] = {};
  normalizeQuat(component.rotation, normalizedComponent);
  const PxQuat inverse(-normalizedComponent[0], -normalizedComponent[1],
                       -normalizedComponent[2], normalizedComponent[3]);
  const float inverseQuat[4] = {inverse.x, inverse.y, inverse.z, inverse.w};
  const float actorQuat[4] = {pose.q.x, pose.q.y, pose.q.z, pose.q.w};
  quatMultiply(inverseQuat, actorQuat, boneRotation);
  normalizeQuat(boneRotation, boneRotation);
  const PxVec3 bone =
      rotate(inverse,
             pose.p - PxVec3(component.translation[0], component.translation[1],
                             component.translation[2]));
  boneTranslation[0] = bone.x, boneTranslation[1] = bone.y,
  boneTranslation[2] = bone.z;
}

void Sim::initComponent(const float *captured) {
  const PxTransform pose = actor->getGlobalPose();
  const PxQuat inverse(-pose.q.x, -pose.q.y, -pose.q.z, pose.q.w);
  const PxVec3 offset =
      rotate(inverse, PxVec3(captured[4] - pose.p.x, captured[5] - pose.p.y,
                             captured[6] - pose.p.z));
  const float inverseQuat[4] = {inverse.x, inverse.y, inverse.z, inverse.w};
  rootTranslation[0] = offset.x, rootTranslation[1] = offset.y,
  rootTranslation[2] = offset.z;
  quatMultiply(inverseQuat, captured, rootRotation);
  std::memcpy(component.rotation, captured, sizeof(component));
  std::memcpy(cachedQuat, component.rotation, sizeof(cachedQuat));
  quatToRotator(ueAtan2, component.rotation, relativeRotation);
  std::memcpy(cachedRotator, relativeRotation, sizeof(cachedRotator));
  updateBone(pose, component, boneRotation, boneTranslation);
}

void Sim::syncComponent() {
  const UeAtan2 atan2 = ueAtan2;
  const PxTransform pose = actor->getGlobalPose();
  const PxVec3 target =
      rotate(pose.q, PxVec3(rootTranslation[0], rootTranslation[1],
                            rootTranslation[2])) +
      pose.p;
  const float goal[3] = {target.x, target.y, target.z};
  const float actorQuat[4] = {pose.q.x, pose.q.y, pose.q.z, pose.q.w};
  alignas(16) float bodyQuat[4] = {};
  quatMultiply(actorQuat, rootRotation, bodyQuat);
  if (!actor->isSleeping() &&
      (!within(goal, component.translation, 3, 1.0f, 1e-4f) ||
       !quatsEqual(bodyQuat, component.rotation, 1e-4f))) {
    float moveRotator[3] = {};
    alignas(16) float moveQuat[4] = {};
    quatToRotator(atan2, bodyQuat, moveRotator);
    rotatorToQuat(moveRotator, moveQuat);
    moveComponent(goal, moveQuat);
  }
  updateBone(pose, component, boneRotation, boneTranslation);
}

bool Sim::moveComponent(const float *goal, const float *moveQuat) {
  float end[3] = {};
  for (int i = 0; i < 3; ++i)
    end[i] = component.translation[i] + (goal[i] - component.translation[i]);
  const bool still = same(end, component.translation, 3);
  if (still && quatsEqual(moveQuat, component.rotation, 1.e-8f))
    return false;
  float newRotator[3] = {};
  if (same(cachedQuat, moveQuat, 4))
    std::memcpy(newRotator, cachedRotator, sizeof(newRotator));
  else {
    alignas(16) float normalized[4] = {};
    normalizeQuat(moveQuat, normalized);
    quatToRotator(ueAtan2, normalized, newRotator);
  }
  const bool diffLocation = !within(end, component.translation, 3, 1.0f, 1e-4f);
  const bool diffRotation = !rotatorsEqual(newRotator, relativeRotation);
  if (!diffLocation && !diffRotation)
    return false;
  std::memcpy(component.translation, end, sizeof(end));
  if (diffRotation) {
    std::memcpy(relativeRotation, newRotator, sizeof(newRotator));
    if (!same(cachedRotator, newRotator, 3)) {
      normalizeRotator(newRotator, cachedRotator);
      rotatorToQuat(cachedRotator, cachedQuat);
    }
  }
  std::memcpy(component.rotation, cachedQuat, sizeof(cachedQuat));
  return true;
}

void Sim::teleport(const float *location, const float *rotator) {
  alignas(16) float quat[4] = {};
  rotatorToQuat(rotator, quat);
  if (!moveComponent(location, quat))
    return;
  const float *q = component.rotation;
  const PxQuat rotation(q[0], q[1], q[2], q[3]);
  alignas(16) float bodyRotation[4] = {};
  quatMultiply(q, boneRotation, bodyRotation);
  const PxVec3 position =
      PxVec3(component.translation[0], component.translation[1],
             component.translation[2]) +
      rotate(rotation, PxVec3(boneTranslation[0], boneTranslation[1],
                              boneTranslation[2]));
  actor->setGlobalPose(
      PxTransform(position, PxQuat(bodyRotation[0], bodyRotation[1],
                                   bodyRotation[2], bodyRotation[3])));
  portStale = true;
}

void Sim::componentRotator(float *rotator) {
  quatToRotator(ueAtan2, component.rotation, rotator);
}

} // namespace monza
