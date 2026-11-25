#include "PxPhysicsAPI.h"
#include "extensions/PxBinaryConverter.h"
#include <cstdio>
#include <cstring>
using namespace physx;
int main(int argc, char** argv) {
    PxDefaultAllocator allocator;
    PxDefaultErrorCallback errors;
    PxFoundation* foundation = PxCreateFoundation(PX_FOUNDATION_VERSION, allocator, errors);
    if (!foundation) return 1;
    if (argc == 3 && !std::strcmp(argv[1], "metadata")) {
        PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale(), false, nullptr);
        if (!physics) return 2;
        PxSerializationRegistry* registry = PxSerialization::createSerializationRegistry(*physics);
        if (!registry) return 3;
        PxDefaultFileOutputStream out(argv[2]);
        if (!out.isValid()) return 4;
        PxSerialization::dumpBinaryMetaData(out, *registry);
        registry->release();
        physics->release();
    } else if (argc == 6 && !std::strcmp(argv[1], "convert")) {
        PxDefaultFileInputData src(argv[2]), dst(argv[3]), in(argv[4]);
        PxDefaultFileOutputStream out(argv[5]);
        if (!src.isValid() || !dst.isValid() || !in.isValid() || !out.isValid()) return 5;
        PxBinaryConverter* converter = PxSerialization::createBinaryConverter();
        if (!converter || !converter->setMetaData(src, dst) || !converter->convert(in, in.getLength(), out)) return 6;
        converter->release();
    } else return 7;
    foundation->release();
}
