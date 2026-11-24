import ctypes
import json
import struct
import time
from ctypes import wintypes
from pathlib import Path
import carla

out = Path(r'Z:\Users\ericle\reverseROAR\opus_work\friction_3lap\friction_trace.jsonl')
client = carla.Client('127.0.0.1', 3214)
client.set_timeout(10.0)
world = client.get_world()
k = ctypes.WinDLL('kernel32', use_last_error=True)
class E(ctypes.Structure):
    _fields_ = [('size',wintypes.DWORD),('usage',wintypes.DWORD),('pid',wintypes.DWORD),('heap',ctypes.c_size_t),('module',wintypes.DWORD),('threads',wintypes.DWORD),('parent',wintypes.DWORD),('priority',wintypes.LONG),('flags',wintypes.DWORD),('name',wintypes.WCHAR*260)]
class M(ctypes.Structure):
    _fields_ = [('base',ctypes.c_void_p),('allocation',ctypes.c_void_p),('allocation_protection',wintypes.DWORD),('partition',wintypes.WORD),('size',ctypes.c_size_t),('state',wintypes.DWORD),('protection',wintypes.DWORD),('kind',wintypes.DWORD)]
k.CreateToolhelp32Snapshot.argtypes=[wintypes.DWORD,wintypes.DWORD]; k.CreateToolhelp32Snapshot.restype=wintypes.HANDLE
k.Process32FirstW.argtypes=[wintypes.HANDLE,ctypes.POINTER(E)]; k.Process32NextW.argtypes=[wintypes.HANDLE,ctypes.POINTER(E)]
k.OpenProcess.argtypes=[wintypes.DWORD,wintypes.BOOL,wintypes.DWORD]; k.OpenProcess.restype=wintypes.HANDLE
k.ReadProcessMemory.argtypes=[wintypes.HANDLE,ctypes.c_void_p,ctypes.c_void_p,ctypes.c_size_t,ctypes.POINTER(ctypes.c_size_t)]; k.ReadProcessMemory.restype=wintypes.BOOL
k.VirtualQueryEx.argtypes=[wintypes.HANDLE,ctypes.c_void_p,ctypes.POINTER(M),ctypes.c_size_t]; k.VirtualQueryEx.restype=ctypes.c_size_t
snap=k.CreateToolhelp32Snapshot(2,0); e=E(); e.size=ctypes.sizeof(e); pids=[]; ok=k.Process32FirstW(snap,ctypes.byref(e))
while ok:
    if e.name.lower()=='carlaue4.exe': pids.append(e.pid)
    ok=k.Process32NextW(snap,ctypes.byref(e))
if len(pids)!=1: raise RuntimeError('Expected one isolated server process: %r'%pids)
h=k.OpenProcess(0x410,False,pids[0])
def read(a,n):
    b=ctypes.create_string_buffer(n); c=ctypes.c_size_t()
    if not k.ReadProcessMemory(h,ctypes.c_void_p(a),b,n,ctypes.byref(c)) or c.value!=n: raise OSError(ctypes.get_last_error(),hex(a))
    return b.raw
deadline=time.time()+30
while time.time()<deadline and not world.get_actors().filter('vehicle.tesla.model3'): time.sleep(.05)
needle=struct.pack('<Q',0x1483704c0); address=0; hits=[]
while address<0x7fffffffffff:
    info=M()
    if not k.VirtualQueryEx(h,ctypes.c_void_p(address),ctypes.byref(info),ctypes.sizeof(info)): break
    base=info.base or 0; size=info.size; address=base+size
    if not size or info.state!=0x1000 or info.protection&0x100 or info.protection&0xff not in (4,8,0x40,0x80) or size>512*1024*1024: continue
    for off in range(0,size,4*1024*1024):
        n=min(4*1024*1024,size-off); b=ctypes.create_string_buffer(n); c=ctypes.c_size_t()
        if k.ReadProcessMemory(h,ctypes.c_void_p(base+off),b,n,ctypes.byref(c)):
            raw=b.raw[:c.value]; ix=raw.find(needle)
            while ix>=0:
                if ix+180<len(raw) and raw[ix+173]==0 and struct.unpack_from('<Q',raw,ix+160)[0]: hits.append(base+off+ix)
                ix=raw.find(needle,ix+1)
if len(hits)!=1: raise RuntimeError('Expected one vehicle memory candidate: %s'%[hex(x) for x in hits])
v=hits[0]; actor=struct.unpack('<Q',read(v+160,8))[0]; w4=struct.unpack('<Q',read(v+112,8))[0]
vehicle=next((a for a in world.get_actors().filter('vehicle.*') if a.type_id=='vehicle.tesla.model3'),None)
if vehicle is None: raise RuntimeError('Tesla API actor not found')
with out.open('w',encoding='utf-8') as f:
    started=time.time(); last_frame=-1
    while time.time()-started<80:
        try:
            s1=world.get_snapshot(); frame=s1.frame
            b1=read(w4,544); pose1=read(actor+144,28); body2actor=read(actor+176,28)
            b2=read(w4,544); pose2=read(actor+144,28)
            s2=world.get_snapshot()
            if frame!=s2.frame or b1!=b2 or pose1!=pose2:
                time.sleep(.003); continue
            vals=[]
            for i in range(4):
                vals.append({'friction_multiplier':struct.unpack_from('<f',b1,160+4*i)[0], 'hit_distance_cm':struct.unpack_from('<f',b1,176+4*i)[0], 'hit_count':struct.unpack_from('<H',b1,192+2*i)[0], 'query_type':struct.unpack_from('<H',b1,200+2*i)[0], 'hit_plane':list(struct.unpack_from('<4f',b1,96+16*i))})
            t=vehicle.get_transform(); loc=t.location
            row={'frame':frame,'server_elapsed_seconds':s1.timestamp.elapsed_seconds,'delta_seconds':s1.timestamp.delta_seconds,'world_actor_id':vehicle.id,'vehicle_address_ephemeral':hex(v),'actor_pointer_ephemeral':hex(actor),'wheel4_pointer_ephemeral':hex(w4),'wheel4_read_twice_equal':True,'physx_pose_read_twice_equal':True,'physx_body2world_quaternion_xyzw':list(struct.unpack_from('<4f',pose1)),'physx_body2world_position_cm_xyz':list(struct.unpack_from('<3f',pose1,16)),'body2actor_pose':list(struct.unpack('<7f',body2actor)),'api_actor_origin_m':[loc.x,loc.y,loc.z],'api_actor_yaw_deg':t.rotation.yaw,'wheels':vals}
            f.write(json.dumps(row)+'\n'); f.flush(); last_frame=frame
            time.sleep(.006)
        except Exception as ex:
            f.write(json.dumps({'error':repr(ex)})+'\n'); f.flush(); time.sleep(.02)
print('samples written to',str(out),flush=True)
