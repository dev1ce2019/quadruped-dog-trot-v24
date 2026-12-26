"""Run from CoursePS2, same Unicorn dependency as test_hex.py.
Calls the compiled code with memory-mapped GPIO, timer and simulated F103
flash registers. No USB or serial access. These are not power or timing tests.
"""
from pathlib import Path
import itertools, math, sys
source=Path('test_hex.py').read_text().split('original=paths()')[0]
exec(source.replace('count=20000','count=1500000'))
from calgen import vector, RADIUS, BOUND
assert Path('OBJ/CoursePS2.hex').is_file()
low,high=[struct.unpack('<12H',u.mem_read(addr(n),24)) for n in ('low_us','high_us')]
def get(name):return list(struct.unpack('<12b',u.mem_read(addr(name),12)))
def pos():return list(struct.unpack('<12H',u.mem_read(addr('next_us'),24)))
def shifted(values,delta):
 return [max(l,min(h,q+d)) for l,h,q,d in zip(low,high,values,delta)]
def shifts(v):return [d for i in range(4) for d in vector(i,*v[3*i:3*i+3])]
def home():
 d=shifts(get('xyz_mm'))
 assert get('joint_trim')==d
 return shifted(mid,d)
def phase():return read('phase')
def rest():
 assert phase()==2
 assert step(key(),3)==home()
def enter():
 rest()
 assert step(key(9),74)==home() and phase()==2
 assert step(key(9))==home() and phase()==6
 assert read('cal_leg')==4
 step(key(),30)
def leave():
 assert phase()==6
 step(key(),20)
 step(key(9),74)
 assert phase()==6
 step(key(9))
 assert phase()==2
 assert step(key(0x410),100)==home() and phase()==2
 rest()
def tap(k,n=60,delay=60):
 assert phase()==6
 initial=pos()
 assert step(key(),4)==initial
 prev=initial
 for packet in [key(k)]*n+[key()]*delay:
  w=step(packet)
  assert all(l<=x<=h for x,l,h in zip(w,low,high))
  assert max(abs(x-y) for x,y in zip(prev,w))<=2
  assert phase()==6 and not read('fault')
  prev=w
 assert w==home(),(w,home())
def select(i):
 assert phase()==6
 k=[0x1000,0x2000,0x8000,0x4000][i]
 before=pos()
 step(key(),4)
 ticks=0
 for _ in range(60):
  assert step(key(k))==before
  ticks+=int(read('ack_left')>0)
 assert read('cal_leg')==i and ticks==5*(i+1),(i,ticks)
 step(key(),3)
def move(j,s,n=20):
 before=get('xyz_mm')
 k=((16,64),(128,32),(1024,2048))[j%3][s<0]
 tap(k,n,12)
 before[j]+=s
 assert get('xyz_mm')==before,(before,get('xyz_mm'))
def axis_check():
 raw=bytes(u.mem_read(addr('cal_xyz'),111132))
 peak=[0.]*3
 j=0
 def fk(i,delta):
  r,a,b=[p+math.radians(d*gen.SIGNS[k]*.09) for k,(p,d) in enumerate(zip(gen.neutral[i],delta),3*i)]
  axis=gen.feet[i][1]-(27 if i%2==0 else -27)
  f=110*math.cos(a)+131.8*math.cos(a+b)
  return 110*math.sin(a)+131.8*math.sin(a+b),axis*math.cos(r)+f*math.sin(r),axis*math.sin(r)-f*math.cos(r)
 for i in range(4):
  base=[mid[k]-gen.BASE[k] for k in range(3*i,3*i+3)]
  zero=fk(i,base)
  for t in itertools.product(range(-RADIUS,RADIUS+1),repeat=3):
   delta=struct.unpack_from('bbb',raw,j)
   j+=3
   assert vector(i,*t)==delta
   assert sum(max(d,0) for d in delta)<=BOUND
   actual=fk(i,[x+d for x,d in zip(base,delta)])
   for axis in range(3):peak[axis]=max(peak[axis],abs(actual[axis]-zero[axis]-t[axis]))
 assert j==len(raw) and max(peak)<.35
 print('PASS all',j//3,'leg offsets in HEX. Maximum stand FK rounding per axis (mm)',[round(v,4) for v in peak])
axis_check()
enter()
assert step(key(16),6)==mid and read('ack_left')==25
step(key(),40)
assert get('xyz_mm')==[0]*12
for i in range(4):
 select(i)
 for j in range(3*i,3*i+3):
  move(j,1,100)
  move(j,-1)
  move(j,-1)
  move(j,1)
  assert pos()==mid
select(3)
for n in range(10):move(11,1)
step(key(1024),6)
assert read('ack_left')==25 and get('xyz_mm')[-1]==10
step(key(),6)
tap(0x100,49)
assert get('xyz_mm')[-1]==10
tap(0x100)
assert pos()==mid
# Noise, unsupported chords and packet loss cannot repeat or start gait.
step(key(64),5)
step(0xffffffff)
assert step(key(64),120)==mid
tap(0x410)
assert pos()==mid
step(key(9),74)
step(0xffffffff)
step(key(9),100)
assert phase()==6
tap(0x101)
assert get('xyz_mm')==[0]*12
print('PASS entry, no implicit selection, LED/buzzer counts, 24 signed directions, debounce, limit, loss and reset')
# A whole robot request may hit the aggregate PWM budget. It must be rejected atomically.
select(2)
for ax,s in [(6,-1),(7,-1),(8,1)]:
 for _ in range(10):move(ax,s)
select(3)
for j in range(10):
 v=get('xyz_mm')
 v[11]-=1
 if sum(max(d,0) for d in shifts(v))>BOUND:
  old=pos()
  step(key(2048),6)
  assert read('ack_left')==25 and step(key(),20)==old and get('xyz_mm')!=v
  break
 move(11,-1)
else:raise AssertionError('budget test did not reach limit')
tap(0x300,90,90)
assert pos()==mid
v=[3,-2,2,-4,3,-1,4,1,-2,-4,-2,2]
for i in range(4):
 select(i)
 for j in range(3*i,3*i+3):
  for _ in range(abs(v[j])):move(j,1 if v[j]>0 else -1)
assert get('xyz_mm')==v and get('saved_mm')==[0]*12
leave()
trim=shifts(v)
baseline=home()
assert baseline==[x+y for x,y in zip(mid,trim)]
print('PASS aggregate budget reject, global reset, exit lock, temporary XYZ offsets',v,'stand',baseline)
# Check motion timing, clipping and recovery for every gait under nonzero XYZ.
tables=paths()
yaw=gen.yaw_paths(tables)
tables[4]=yaw[18]
def run(button,table,start,limit):
 step(key(),4)
 assert step(key(button),24 if button==0x300 else 2)==baseline
 prev=baseline
 for t,r in enumerate(table+([] if button==0x300 else table[start:])):
  exp=shifted(r,trim)
  diff=[x-y for x,y in zip(exp,prev)]
  peak=max(map(abs,diff))
  if peak>limit:
   assert t<2 and button in (0x410,0x440),(button,t,peak)
   exp=[x+int(d*limit/peak) for x,d in zip(prev,diff)]
  w=step(key(button))
  assert exp==w,(button,t,w,exp)
  if t%15==0:check_output(w)
  prev=w
 assert step(key(),60)==baseline and phase()==2
for i,k in enumerate([16,64,128,32,1040,1088,1152,1056,0x810,0x300]):
 run(k,tables[i],gen.STARTS[i],5 if i==9 else 30 if i in [4,5,8] else 54)
def action(k):
 step(key(),4)
 step(key(k),60)
 step(key(),20)
action(0x4200)
for _ in range(12):action(0x2200)
for idx in range(-12,21):
 if idx>-12:action(0x8200)
 run(0x410,yaw[idx],0,30)
action(0x1200)
action(0x1001)
assert pos()==shifted(gen.adjusted(mid,1),trim)
step(key(9),80)
assert step(key(),40)==baseline and phase()==6
assert get('xyz_mm')==v
print('PASS nonzero XYZ V24 playback, all gait modes, 33 yaw paths, clipping, RH fine clear, timer samples')
# Emulate flash status, W1C, LOCK keys, only 1->0 writes. Snapshot after
# every halfword for partial writes. Numeric timer margin is tested separately.
NV=0x8038000
FLASH=0x40022000
RCC=0x40021000
FSIZE=0x1ffff7e0
TIM=0x40012c00
u.mem_map(0x1ffff000,0x1000)
def write32(p,n):u.mem_write(p,struct.pack('<I',n))
write32(RCC,3)
write32(FLASH+16,128)
u.mem_write(FSIZE,struct.pack('<H',256))
u.mem_write(NV,b'\xff'*32768)
writes=[]
def flash_write(em,access,address,size,value,data):
 if address==FLASH+4 and value==0xcdef89ab:
  assert reg(FLASH+4)==0x45670123
  write32(FLASH+16,0)
 if NV<=address<NV+32768:
  assert size==2 and address%2==0 and reg(FLASH+16)==1
  assert bytes(em.mem_read(address,2))==b'\xff\xff'
  assert read('slot')==0 and read('phase')==6 and not read('fault')
  assert reg(TIM+36)+300<reg(TIM+44)
  writes.append(address)
  write32(FLASH+12,32)
u.hook_add(UC_HOOK_MEM_WRITE,flash_write,begin=FLASH,end=FLASH+20)
u.hook_add(UC_HOOK_MEM_WRITE,flash_write,begin=NV,end=NV+32767)
def save():
 raw=get('xyz_mm')
 step(key(),5)
 assert step(key(512),49)==home() and read('nv_state')==0
 step(key(512))
 assert read('nv_state')==1
 start=len(writes)
 for i in range(16):
  check_output(home())
  assert len(writes)==start+i+1 and reg(FLASH+16)==128
  assert read('nv_state')==(2 if i==15 else 1)
  assert step(key(16))==home() and get('xyz_mm')==raw
 assert get('saved_mm')==raw
 assert read('ack_left')==5 and read('cal_more')==2
 step(key(),40)
def reboot(data,expected,size=256):
 global tick
 tick=0
 u.mem_write(NV,data+b'\xff'*(32768-len(data)))
 u.mem_write(FSIZE,struct.pack('<H',size))
 u.mem_write(0x20000000,bytes(0x800))
 u.mem_write(addr('slot'),bytes([12]))
 call(addr('cal_load'))
 assert get('xyz_mm')==get('saved_mm')==expected,(get('xyz_mm'),expected)
 call(addr('init_centers'))
 assert pos()==home()
 assert not read('mask')
 step(key(),5)
 step(key(8),3)
 step(key(),24)
 assert pos()==home() and read('mask')==4095
 rest()
def nextslot():return int.from_bytes(u.mem_read(addr('nv_next'),2),'little')
zero=[0]*12
save()
assert writes==[NV+2*i for i in range(16)]
record=bytes(u.mem_read(NV,32))
reboot(record,v)
assert nextslot()==1
enter()
tap(512,80)
assert len(writes)==16 and nextslot()==1
select(0)
move(0,1)
tap(0x101,60)
assert get('xyz_mm')==v
move(0,1)
v2=get('xyz_mm')
save()
records=bytes(u.mem_read(NV,64))
assert writes==[NV+2*i for i in range(32)]
reboot(records,v2)
assert nextslot()==2
for i in range(16):
 reboot(records[:32+2*i],v)
 assert nextslot()==(1 if not i else 2)
for i in [32,34,39,60,62]:
 corrupt=bytearray(records)
 corrupt[i]^=1
 reboot(bytes(corrupt),v)
reboot(records,v2)
enter()
tap(0x300,90,90)
save()
reboot(bytes(u.mem_read(NV,96)),zero)
print('PASS simulated flash: verified writes on 16 separate PWM gaps, no duplicate save, reload, revert, 16 incomplete records, bad CRC/commit, saved defaults')
def fail_save():
 assert phase()==6
 step(key(),5)
 step(key(512),50)
 assert read('nv_state')==3
 step(key())
 assert read('ack_left')==25 and get('saved_mm')==zero
for data,size in [(b'',128),(b'UNKNOWN',256),(bytes([0xc1,0x24])+bytes(30),65535),(bytes([0xc1,0x24])+bytes(30),256)]:
 if len(data)==32 and size==256:data=data*1024
 reboot(data,zero,size)
 assert nextslot()==1024
 enter()
 select(0)
 move(0,1)
 fail_save()
 leave()
reboot(b'',zero)
enter()
select(2)
move(7,1)
count=len(writes)
for clk,cnt in [(0,0),(3,1490)]:
 write32(RCC,clk)
 write32(TIM+36,cnt)
 step(key(),50)
 step(key(512),50)
 assert read('nv_state')==1
 check_output(home())
 assert read('nv_state')==3 and len(writes)==count
 step(key())
 assert read('ack_left')==25
write32(TIM+36,0)
save()
assert nextslot()==1
print('PASS unsupported size, occupied region, full journal, not-ready clock or short idle gap refuse writes. Retry OK.')
print('PASS V24 calibration tests complete. No physical board attached.')

