"""Run in CoursePS2, passing the previous V23 CoursePS2 directory."""
import sys
from struct import unpack,iter_unpack
from pathlib import Path
from hashlib import sha256
import re
def image(d):
  p=d/'CoursePS2'
  values={}
  for line in (p/'OBJ/CoursePS2.hex').read_text().splitlines():
    rec=bytes.fromhex(line[1:])
    assert sum(rec)%256==0
    if rec[3]==4: base=int.from_bytes(rec[4:6],'big')<<16
    if rec[3]==0:
        address=base+int.from_bytes(rec[1:3],'big')
        for i,x in enumerate(rec[4:-1]):values[address+i]=x
  m=(p/'USER/Listings/CoursePS2.map').read_text(errors='ignore')
  def get(n):
    match=re.search(r'^    '+n+r' +(0x[0-9a-f]+) +Data +(\d+)',m,re.M)
    addr,size=int(match[1],16),int(match[2])
    return bytes(values[addr+i] for i in range(size))
  return get,values
old,oldbytes=image(Path(sys.argv[1]).resolve().parent)
new,newbytes=image(Path('..'))
assert min(newbytes)==0x08000000 and max(newbytes)<0x08038000
for name in ['midpose','v11_pose','v12_pose','v15_pose','rear_compare','motor','fine_us','periods','loop_start','low_us','high_us']:
    assert old(name)==new(name),name
    print(name,'matches V23,',len(new(name)),'bytes')
trim=list(iter_unpack('<12b',new('fine_us')))
low,high=[unpack('<12H',new(k)) for k in ('low_us','high_us')]
assert len(trim)==9
total=0
for i in range(10):
    name='gait%d'%i
    assert old(name)==new(name)
    rows=list(iter_unpack('<12H',new(name)))
    if i in (4,5,8):
        start=190 if i==8 else 0
        assert len(rows)==start+75
        peak=max(abs(x-y) for a,b in zip(rows,rows[1:]+[rows[start]]) for x,y in zip(a,b))
        assert peak<=30 and len(set(rows[start:]))==75
        print(name,'peak jump',peak,'us, steady cycle 75 x 20 ms')
    for row in rows:
        for delta in trim:
            r=[x+y for x,y in zip(row,delta)]
            assert sum(r)<=19500 and all(l<=x<=h and abs(x-1500)<=333 for x,l,h in zip(r,low,high))
        total+=1
assert total==1275
fwd,back=[list(iter_unpack('<12H',new('gait%d'%k))) for k in (4,5)]
assert back==[fwd[(39-j)%75] for j in range(75)]
print('PASS all 1275 original V23 rows match V24 at zero bias.')
assert new('yaw_left18')==old('yaw_left18')
print('PASS V23 and V24 default: 75 x 12 commands byte-identical')
seen=set()
for n in range(-12,21):
    name=('yaw_left'+str(n) if n>0 else 'yaw_right'+str(-n)) if n else 'gait4'
    rows=list(iter_unpack('<12H',new(name)))
    assert len(rows)==75 and (rows==fwd)==(n==0)
    assert new(name) not in seen
    seen.add(new(name))
    assert old(name)==new(name)
    assert max(abs(x-y) for a,b in zip(rows,rows[1:]+rows[:1]) for x,y in zip(a,b))<=30
    for row in rows:
        for delta in trim:
            r=[x+y for x,y in zip(row,delta)]
            assert sum(r)<=19500 and all(l<=x<=h and abs(x-1500)<=333 for x,l,h in zip(r,low,high))
print('PASS 33 distinct forward paths x 9 height settings within V23 limits. All 33 V23 paths retained.')
for root in (Path(sys.argv[1]),Path.cwd()):
    print('SHA256',sha256((root/'OBJ/CoursePS2.hex').read_bytes()).hexdigest())
