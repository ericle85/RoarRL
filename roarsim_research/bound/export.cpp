#include "PxPhysicsAPI.h"
#include <cstdio>
#include <cstdlib>
using namespace physx;
static void tri(FILE*o,int kind,PxVec3 a,PxVec3 b,PxVec3 c){float v[10]={(float)kind,a.x,a.y,a.z,b.x,b.y,b.z,c.x,c.y,c.z};fwrite(v,4,10,o);}
int main(int,char**argv){
  PxDefaultAllocator al; PxDefaultErrorCallback er;
  PxFoundation*f=PxCreateFoundation(PX_FOUNDATION_VERSION,al,er);
  PxTolerancesScale sc; sc.length=100; sc.speed=1000;
  PxPhysics*p=PxCreatePhysics(PX_PHYSICS_VERSION,*f,sc,false,nullptr);
  PxSerializationRegistry*r=PxSerialization::createSerializationRegistry(*p);
  PxDefaultFileInputData in(argv[1]); void*m=nullptr; posix_memalign(&m,PX_SERIAL_FILE_ALIGN,in.getLength()); in.read(m,in.getLength());
  PxCollection*c=PxSerialization::createCollectionFromBinary(m,*r,nullptr);
  FILE*o=fopen(argv[2],"wb"); int counts[8]={0};
  for(PxU32 i=0;i<c->getNbObjects();++i){
    PxBase&ob=c->getObject(i);
    if(PxConvexMesh*cm=ob.is<PxConvexMesh>()){ for(PxU32 k=0;k<cm->getNbVertices();k++){PxVec3 v=cm->getVertices()[k]; tri(o,10+(int)c->getId(ob),v,v,v);} continue;}
    PxRigidStatic*s=ob.is<PxRigidStatic>(); if(!s) continue;
    PxShape*sh[64]; PxU32 n=s->getShapes(sh,64);
    for(PxU32 j=0;j<n;j++){
      PxTransform T=s->getGlobalPose()*sh[j]->getLocalPose(); PxGeometryHolder g=sh[j]->getGeometry();
      PxMaterial*mat; sh[j]->getMaterials(&mat,1); int kind=(int)(mat->getStaticFriction()*100+0.5f);
      counts[g.getType()]++;
      if(g.getType()==PxGeometryType::eTRIANGLEMESH){auto&t=g.triangleMesh(); PxMeshScale S=t.scale; auto*mesh=t.triangleMesh; const PxVec3*V=mesh->getVertices(); bool b16=mesh->getTriangleMeshFlags()&PxTriangleMeshFlag::e16_BIT_INDICES;
        for(PxU32 k=0;k<mesh->getNbTriangles();k++){PxU32 id[3]; for(int q=0;q<3;q++) id[q]=b16?((const PxU16*)mesh->getTriangles())[3*k+q]:((const PxU32*)mesh->getTriangles())[3*k+q];
          tri(o,kind,T.transform(S.transform(V[id[0]])),T.transform(S.transform(V[id[1]])),T.transform(S.transform(V[id[2]])));}}
      else if(g.getType()==PxGeometryType::eBOX){PxVec3 h=g.box().halfExtents; PxVec3 C[8]; for(int q=0;q<8;q++) C[q]=T.transform(PxVec3(q&1?h.x:-h.x,q&2?h.y:-h.y,q&4?h.z:-h.z));
        int F[12][3]={{0,1,3},{0,3,2},{4,6,7},{4,7,5},{0,4,5},{0,5,1},{2,3,7},{2,7,6},{0,2,6},{0,6,4},{1,5,7},{1,7,3}}; for(auto&q:F) tri(o,kind,C[q[0]],C[q[1]],C[q[2]]);}
      else if(g.getType()==PxGeometryType::eCONVEXMESH){auto&cv=g.convexMesh(); auto*cm=cv.convexMesh; const PxU8*ib=cm->getIndexBuffer(); const PxVec3*V=cm->getVertices();
        for(PxU32 k=0;k<cm->getNbPolygons();k++){PxHullPolygon hp; cm->getPolygonData(k,hp); for(int q=1;q+1<hp.mNbVerts;q++) tri(o,kind,T.transform(cv.scale.transform(V[ib[hp.mIndexBase]])),T.transform(cv.scale.transform(V[ib[hp.mIndexBase+q]])),T.transform(cv.scale.transform(V[ib[hp.mIndexBase+q+1]])));}}
    }
  }
  fclose(o); for(int q=0;q<8;q++) printf("geomtype %d count %d\n",q,counts[q]);
}
