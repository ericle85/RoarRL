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
    } else if (argc == 4 && !std::strcmp(argv[1], "track")) {
        PxPhysics* physics = PxCreatePhysics(PX_PHYSICS_VERSION, *foundation, PxTolerancesScale(), false, nullptr);
        PxSerializationRegistry* registry = PxSerialization::createSerializationRegistry(*physics);
        PxDefaultFileInputData in(argv[2]);
        if (!in.isValid()) return 8;
        void* memory = nullptr;
        if (posix_memalign(&memory, PX_SERIAL_FILE_ALIGN, in.getLength())) return 9;
        in.read(memory, in.getLength());
        PxCollection* scene = PxSerialization::createCollectionFromBinary(memory, *registry, nullptr);
        if (!scene) return 10;
        PxCollection* track = PxCreateCollection();
        for (PxU32 i = 0; i < scene->getNbObjects(); ++i) {
            PxBase& object = scene->getObject(i);
            if (object.is<PxRigidStatic>()) track->add(object);
            PxRigidDynamic* car = object.is<PxRigidDynamic>();
            if (!car || car->getNbShapes() != 5) continue;
            PxShape* shapes[2];
            car->getShapes(shapes, 2);
            PxConvexMeshGeometry chassis, wheel;
            shapes[0]->getConvexMeshGeometry(chassis);
            shapes[1]->getConvexMeshGeometry(wheel);
            track->add(*chassis.convexMesh, 1);
            track->add(*wheel.convexMesh, 2);
        }
        PxSerialization::complete(*track, *registry);
        PxDefaultFileOutputStream out(argv[3]);
        if (!out.isValid() || !PxSerialization::serializeCollectionToBinary(out, *track, *registry)) return 11;
    } else return 7;
    foundation->release();
}
