#include <cstdio>
#include <cstdint>
#include "NpRigidDynamic.h"

int main() {
    using namespace physx;
    using BodyTemplate = NpRigidBodyTemplate<PxRigidDynamic>;
    auto* object = reinterpret_cast<BodyTemplate*>(0x1000);
    auto bodyOffset = reinterpret_cast<std::uintptr_t>(&object->getScbBodyFast()) - reinterpret_cast<std::uintptr_t>(object);
    auto coreOffset = Scb::Body::getScOffset();
    auto* pxCore = reinterpret_cast<PxsBodyCore*>(0x2000);
    auto* bodyCore = &Sc::BodyCore::getCore(*pxCore);
    auto bodyCoreOffset = reinterpret_cast<std::uintptr_t>(pxCore) - reinterpret_cast<std::uintptr_t>(bodyCore);
    std::printf("body=%zu bodycore=%zu pxcore=%zu rigidactor=%zu pxsrigid=%zu pxtransform=%zu flags=%zu\n", bodyOffset, coreOffset, bodyCoreOffset, sizeof(NpRigidDynamic), sizeof(PxsRigidCore), sizeof(PxTransform), offsetof(PxsRigidCore, mFlags));
}
