#define private public
#define protected public
#include "vehicle/PxVehicleSDK.h"
#include "vehicle/PxVehicleComponents.h"
#include "vehicle/PxVehicleWheels.h"
#include "vehicle/PxVehicleDrive4W.h"
#include "PxVehicleSuspWheelTire4.h"
#include <cstdio>
#include <vector>
#include <cstring>
using namespace physx;
int main(int, char**argv){
  FILE*f=fopen(argv[1],"rb"); std::vector<unsigned char> b(4096); size_t n=fread(b.data(),1,4096,f);
  uint32_t s[7]; memcpy(s,b.data(),28);
  printf("sizes %u %u %u %u %u %u %u | local %zu %zu %zu\n",s[0],s[1],s[2],s[3],s[4],s[5],s[6],sizeof(PxVehicleWheelsSimData),sizeof(PxVehicleWheels4SimData),sizeof(PxVehicleDriveSimData4W));
  const unsigned char*at=b.data()+28;
  alignas(16) unsigned char wb[sizeof(PxVehicleWheelsSimData)]; memcpy(wb,at,sizeof wb); auto&w=*reinterpret_cast<PxVehicleWheelsSimData*>(wb); at+=sizeof wb;
  alignas(16) unsigned char w4b[sizeof(PxVehicleWheels4SimData)]; memcpy(w4b,at,sizeof w4b); auto&w4=*reinterpret_cast<PxVehicleWheels4SimData*>(w4b); at+=sizeof w4b;
  const PxVehicleAntiRollBarData*arb=reinterpret_cast<const PxVehicleAntiRollBarData*>(at);
  for(unsigned i=0;i<s[3]*2;i++) printf("arb %u %u %u %g\n",i,arb[i].mWheel0,arb[i].mWheel1,arb[i].mStiffness);
  printf("active arbs %u\n",w.mNbActiveAntiRollBars);
  for(int i=0;i<4;i++) printf("geom w%d centre %g %g %g susp %g %g %g tire %g %g %g dir %g %g %g\n",i,
    w4.mWheelCentreOffsets[i].x,w4.mWheelCentreOffsets[i].y,w4.mWheelCentreOffsets[i].z,
    w4.mSuspForceAppPointOffsets[i].x,w4.mSuspForceAppPointOffsets[i].y,w4.mSuspForceAppPointOffsets[i].z,
    w4.mTireForceAppPointOffsets[i].x,w4.mTireForceAppPointOffsets[i].y,w4.mTireForceAppPointOffsets[i].z,
    w4.mSuspDownwardTravelDirections[i].x,w4.mSuspDownwardTravelDirections[i].y,w4.mSuspDownwardTravelDirections[i].z);
  at+=s[3]*2*sizeof(PxVehicleAntiRollBarData);
  alignas(16) unsigned char db[sizeof(PxVehicleDriveSimData4W)]; memcpy(db,at,sizeof db); auto&d=*reinterpret_cast<PxVehicleDriveSimData4W*>(db);
  auto&lf=w.mNormalisedLoadFilter;
  printf("loadfilter minN %.9g minF %.9g maxN %.9g maxF %.9g\n",lf.mMinNormalisedLoad,lf.mMinFilteredNormalisedLoad,lf.mMaxNormalisedLoad,lf.mMaxFilteredNormalisedLoad);
  for(int i=0;i<4;i++){auto&t=w4.mTires[i];auto&s=w4.mSuspensions[i];auto&wh=w4.mWheels[i];
    printf("w%d tire type %u latX %g latY %g longPerG %g graph (%g,%g)(%g,%g)(%g,%g) | susp sprung %g k %g c %g maxC %g maxD %g | wheel r %g mass %g moi %g damp %g brake %g hb %g steer %g | restLoad %g\n",i,t.mType,t.mLatStiffX,t.mLatStiffY,t.mLongitudinalStiffnessPerUnitGravity,
    t.mFrictionVsSlipGraph[0][0],t.mFrictionVsSlipGraph[0][1],t.mFrictionVsSlipGraph[1][0],t.mFrictionVsSlipGraph[1][1],t.mFrictionVsSlipGraph[2][0],t.mFrictionVsSlipGraph[2][1],
    s.mSprungMass,s.mSpringStrength,s.mSpringDamperRate,s.mMaxCompression,s.mMaxDroop,wh.mRadius,wh.mMass,wh.mMOI,wh.mDampingRate,wh.mMaxBrakeTorque,wh.mMaxHandBrakeTorque,wh.mMaxSteer,w4.mTireRestLoads[i]);}
  auto&e=d.mEngine; printf("engine peak %g maxOmega %g dFull %g dZeroEng %g dZeroDis %g moi %g\n",e.mPeakTorque,e.mMaxOmega,e.mDampingRateFullThrottle,e.mDampingRateZeroThrottleClutchEngaged,e.mDampingRateZeroThrottleClutchDisengaged,e.mMOI);
  for(int i=0;i<e.mTorqueCurve.getNbDataPairs();i++) printf(" curve %g %g\n",e.mTorqueCurve.getX(i),e.mTorqueCurve.getY(i));
  auto&g=d.mGears; printf("gears n %u final %g switch %g ratios",g.mNbRatios,g.mFinalRatio,g.mSwitchTime); for(unsigned i=0;i<g.mNbRatios;i++) printf(" %g",g.mRatios[i]); printf("\n");
  printf("ackermann accuracy %g front %g rear %g axle %g\n",d.mAckermannGeometry.mAccuracy,d.mAckermannGeometry.mFrontWidth,d.mAckermannGeometry.mRearWidth,d.mAckermannGeometry.mAxleSeparation);
  printf("clutch %g diff type %d split %g %g %g %g\n",d.mClutch.mStrength,d.mDiff.mType,d.mDiff.mFrontRearSplit,d.mDiff.mFrontLeftRightSplit,d.mDiff.mRearLeftRightSplit,d.mDiff.mCentreBias);
}
