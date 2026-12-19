"""Package A/B images and initial metadata. No device access."""
import pathlib,struct,zlib,sys
if not __debug__: raise RuntimeError('packaging requires Python assertions')
out=pathlib.Path('build/ab')
def crc32c(data):
    c=0xffffffff
    for byte in data:
        c^=byte
        for _ in range(8): c=(c>>1)^(0x82f63b78 if c&1 else 0)
    return c^0xffffffff
assert crc32c(b'123456789')==0xe3069283
def package(name,addr,expected):
    app=bytearray((out/(name+'.raw')).read_bytes())
    assert struct.unpack_from('<4sIII',app,512)==(b'K8G2',addr,0,expected)
    sp,pc=struct.unpack_from('<II',app)
    assert sp==0x20005800 and (pc&1) and addr+528<=pc<addr+len(app)
    app.extend(b'\xff'*(-(len(app)+4)%8))
    assert len(app)+4<=16384
    struct.pack_into('<I',app,520,len(app)+4)
    app.extend(struct.pack('<I',crc32c(app)))
    (out/(name+'.bin')).write_bytes(app)
    print(name,hex(addr),len(app),'inner=%08X crc=%08X'%(crc32c(app[:-4]),zlib.crc32(app)))
    return app
if sys.argv[1:] in ([],['--inventory-only']):
    package('inventory-b',0x08011800,0x00010700)
    if sys.argv[1:]: sys.exit(0)
if sys.argv[1:] in ([],['--wide-only']):
    package('wide-a',0x08004000,0x00010600)
    if sys.argv[1:]: sys.exit(0)
if sys.argv[1:]==['--imu-only']:
    package('imu-b',0x08011800,0x00010500)
    sys.exit(0)
if sys.argv[1:] not in ([],['--sample-only']): raise ValueError('bad arguments')
sample=package('sample-a',0x08004000,0x00010400)
if sys.argv[1:]: sys.exit(0)
package('imu-b',0x08011800,0x00010500)
boot=(out/'boot.bin').read_bytes()
assert len(boot)<=16384 and struct.unpack_from('<I',boot)[0]==0x20005800
a=package('app-a',0x08004000,0x00010200)
b=package('app-b',0x08011800,0x00010300)
assert zlib.crc32(a)!=zlib.crc32(b)
r=struct.pack('<4sI4BIII',b'KAB1',1,0,255,0,0,0x00010200,0,0)
r+=struct.pack('<I4s',zlib.crc32(r),b'DONE')
assert len(r)==32
(out/'initial.rec').write_bytes(r)
factory=bytearray(b'\xff'*131072)
factory[:len(boot)]=boot
factory[0x4000:0x4000+len(a)]=a
factory[0x1f000:0x1f020]=r
(out/'factory.bin').write_bytes(factory)
print('factory: boot + stable A + one metadata record; B erased')
