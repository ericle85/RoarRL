#include <cstdio>
#include <cstdint>
#include <cstddef>
#define private public
#include "NpRigidDynamic.h"
#include "NpShape.h"
#include "NpShapeManager.h"
#include "ScbShape.h"
#include "CmPtrTable.h"
#include "GuGeometryUnion.h"
#include "PxvGeometry.h"
#include "GuConvexMesh.h"
#include "GuConvexMeshData.h"
#undef private
struct ExposedDynamic : physx::NpRigidDynamic { static std::size_t offset() { auto p = reinterpret_cast<ExposedDynamic*>(0x1000); return reinterpret_cast<std::uintptr_t>(&p->mShapeManager) - 0x1000; } };
struct ExposedMesh : physx::Gu::ConvexMesh { static std::size_t offset() { auto p = reinterpret_cast<ExposedMesh*>(0x1000); return reinterpret_cast<std::uintptr_t>(&p->mHullData) - 0x1000; } };
int main() {
    std::printf("dynamic=%zu manager=%zu shape=%zu scb=%zu ptrtable=%zu shape_manager_offset=%zu shape_mActor_offset=%zu shape_scb_offset=%zu scb_core_offset=%zu scb_core_size=%zu convex_mesh_offset=%zu pxscore_geometry_offset=%zu pxscore_size=%zu mesh_hull_data_offset=%zu hull_data_size=%zu hull_poly_size=%zu\n", sizeof(physx::NpRigidDynamic), sizeof(physx::NpShapeManager), sizeof(physx::NpShape), sizeof(physx::Scb::Shape), sizeof(physx::Cm::PtrTable), ExposedDynamic::offset(), offsetof(physx::NpShape, mActor), offsetof(physx::NpShape, mShape), physx::Scb::Shape::getScOffset(), sizeof(physx::Sc::ShapeCore), offsetof(physx::PxConvexMeshGeometryLL, convexMesh), offsetof(physx::PxsShapeCore, geometry), sizeof(physx::PxsShapeCore), ExposedMesh::offset(), sizeof(physx::Gu::ConvexHullData), sizeof(physx::Gu::HullPolygonData));
}
