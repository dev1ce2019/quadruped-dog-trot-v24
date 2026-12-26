from unicorn import *
from unicorn.arm_const import *
import struct,pathlib,re
u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
for a in [0x8000000,0x20000000,0x40000000]:u.mem_map(a,0x40000)
u.mem_map(0x42000000,0x400000)  # bit-band writes by the board init routines
u.mem_map(0xe000e000,0x1000)    # NVIC and system control registers
p=pathlib.Path('OBJ/CoursePS2.hex')
for l in p.read_text().splitlines():
 b=bytes.fromhex(l[1:]);assert sum(b)%256==0
 if b[3]==4:base=int.from_bytes(b[4:6],'big')<<16
 if b[3]==0:u.mem_write(base+int.from_bytes(b[1:3],'big'),b[4:-1])
def call(a,x=0):
 u.reg_write(UC_ARM_REG_SP,0x2000b000);u.reg_write(UC_ARM_REG_LR,0x8030001);u.reg_write(UC_ARM_REG_R0,x)
 u.emu_start(a,0x8030000,count=20000)
 assert u.reg_read(UC_ARM_REG_PC)==0x8030000
 return u.reg_read(UC_ARM_REG_R0)
import generate as gen
from generate import paths, LOOP, PERIOD, PREP
m=pathlib.Path('USER/Listings/CoursePS2.map').read_text(errors='ignore')
from functools import lru_cache
@lru_cache(None)
def addr(n):return int(re.search(r'^    '+n+r' +(0x[0-9a-f]+)',m,re.M)[1],16)
motion=addr('motion')
A,B,C=0x40010800,0x40010c00,0x40011000
pins=[(A,0),(B,4),(A,15),(B,5),(B,3),(A,1),
      (B,6),(C,6),(A,8),(C,7),(B,14),(B,7)]
def reg(a):
 return int.from_bytes(u.mem_read(a,4),'little')
u.reg_write(UC_ARM_REG_R1,1)
call(addr('GPIO_PinRemapConfig'),0x00300200)
for f in ('Servo_GPIO_Init','PS2_Init','init_beep','init_led'):
 call(addr(f))
assert reg(0x40010004)&0x7000000==0x2000000
for i,(port,bit) in enumerate(pins):
 assert struct.unpack('<IHxx',u.mem_read(addr('motor')+8*i,8))==(port,1<<bit)
 assert (reg(port+4*(bit//8))>>(4*(bit%8)))&15 in (1,2,3),i
from generate import MID as mid, BASE
def read(n):return int.from_bytes(u.mem_read(addr(n),2 if n=='mask' else 1),'little')
def step(d,num=1):
 for _ in range(num):
  call(motion,d)
  w=list(struct.unpack('<12H',u.mem_read(addr('next_us'),24)))
  assert all(max(abs(v-BASE[i]),abs(v-gen.V9_BASE[i]),abs(v-gen.V10_BASE[i]),abs(v-gen.V11_BASE[i]),abs(v-gen.V12_BASE[i]))<=333 for i,v in enumerate(w))
  assert w[10]>=1337
  assert max(abs(v-1500) for v in w)<=333 and sum(w)<19500
 return w
call(addr('init_centers'))
def key(k=0):return ((65535^k)<<16)|0x5a73
step(key(8),10);assert not read('mask')
step(key(),5);step(key(8),4)
for t in range(20):
 assert read('mask')==[0x249,0x6db,4095][t//10]
 assert step(key(16))==mid
assert read('mask')==4095 and read('ack_left')==6
assert reg(A+16)==1<<12 and reg(C+20)==1<<13
assert step(key(16),6)==mid and read('ack_left')==0
assert reg(A+20)==1<<12 and reg(C+16)==1<<13
assert step(key(16),25)==mid
u.mem_write(addr('slot'),bytes([12]))
tick=0
def check_output(w):
 global tick
 assert read('mask')==4095 and not read('fault')
 u.mem_write(addr('heartbeat'),struct.pack('<I',tick))
 for j in range(13):
  # Clear the emulated write-only registers to detect missing pin writes.
  if j: u.mem_write(pins[j-1][0]+16,bytes(4))
  if j!=1: u.mem_write(pins[j-2 if j else 11][0]+20,bytes(4))
  call(addr('TIM1_UP_IRQHandler'))
  assert int.from_bytes(u.mem_read(0x40012c2c,2),'little')==(w[j-1]-1 if j else 19999-sum(w))
  if j:
   port,bit=pins[j-1]
   assert reg(port+16)==1<<bit,(tick,j,'set')
  if j!=1:
   port,bit=pins[j-2 if j else 11]
   assert reg(port+20)==1<<bit,(tick,j,'reset')
 assert not read('fault')
 tick+=1
original=paths()
yaw=gen.yaw_paths(original)
tables=original.copy()
tables[4]=yaw[gen.YAW_DEFAULT]
keys=[16,64,128,32,1040,1088,1152,1056,0x810]
def playback(i,cycles=1):
 rows=tables[i]
 start=gen.STARTS[i]
 seq=rows+rows[start:]*(cycles-1)
 if i in (4,5):
  prev=mid
  for j in range(2):
   diff=[x-y for x,y in zip(seq[j],prev)]
   peak=max(map(abs,diff))
   assert peak>30
   prev=[x+int(d*30/peak) for x,d in zip(prev,diff)]
   seq[j]=prev
  assert max(abs(a-b) for a,b in zip(seq[2],prev))<=30
 return seq
for i,k in enumerate(keys):
 step(key(),5)
 assert step(key(k),2)==mid
 for t,row in enumerate(playback(i,3)):
  w=step(key(k))
  assert w==row,(t,k,w,row)
  check_output(w)
 assert step({16:key(),64:0xffffffff,128:key(32),32:key(48)}[k&255],14)==mid
 assert not read('fault')
assert step(0,50)==mid
assert (PREP,LOOP,PERIOD)==(40,190,75)
assert gen.STARTS[4:6]==[0,0] and len(tables[4])==len(tables[5])==75
assert gen.STARTS[8]==190 and len(tables[8])==265
for chord,i in ((0x410,4),(0x440,5)):
 step(key(),5)
 assert step(key(chord),2)==mid
 out=[step(key(chord)) for _ in range(225)]
 assert out[0]!=mid and out[2:]==(tables[i]*3)[2:]
 assert len(set(map(tuple,out[:75])))==75
 assert out[75:150]==out[150:225]==tables[i]
 assert max(abs(a-b) for u,v in zip([mid]+out,out) for a,b in zip(u,v))<=30
 assert step(key(),20)==mid
print('PASS immediate L1 forward/reverse phase, only 2 initial slew-limited ticks, 3 x 75 frames, no extra ticks')
for k,i in [(1040,4),(1088,5)]:
 for n,stop in [(1,key()),(2,0xffffffff),(20,key()),(63,0xffffffff),(98,key(16)),(155,key(k^80))]:
  step(key(),5)
  assert step(key(k),2)==mid
  for row in playback(i,3)[:n]:
   assert step(key(k))==row
  assert step(stop,14)==mid
  assert not read('fault')
assert gen.REAR_COMPARE==[1500,1399,1557,1444,1712,1475,1611,1559,1493,1611,1594,1484]
assert gen.V9_BASE[10]==1667 and gen.V10_BASE[10]==1660
assert gen.V15_MID==[1500,1399,1557,1444,1712,1475,1611,1501,1473,1611,1534,1459]
assert mid==gen.V15_MID[:10]+[1580,1533]
assert list(struct.unpack('<12H',u.mem_read(addr('v15_pose'),24)))==gen.V15_MID
assert gen.V11_MID==[1500,1352,1555,1444,1668,1477]+mid[6:]
assert gen.V12_MID==[1500,1399,1557,1444,1712,1475,1611,1507,1482,1611,1540,1468]
assert gen.HEIGHT_US==[0]*7+[-6,-9,0,-6,-9]
assert list(struct.unpack('<12H',u.mem_read(addr('v12_pose'),24)))==gen.V12_MID
assert gen.REAR_US==[0]*7+[-52,-11,0,-54,-16]
assert gen.rear_trim((0.,0.))==[0]*12
assert list(struct.unpack('<12H',u.mem_read(addr('rear_compare'),24)))==gen.REAR_COMPARE
assert list(struct.unpack('<108b',u.mem_read(addr('fine_us'),108)))==sum(gen.FINE,[])
assert gen.LEVEL_US==[0,10,16,0,10,16,0,-7,-12,0,-7,-11]
assert gen.level_trim((0.,0.))==[0]*12
for label,fn in [('low_us',min),('high_us',max)]:
 assert list(struct.unpack('<12H',u.mem_read(addr(label),24)))==[fn(c) for c in zip(*gen.all_outputs(original,yaw))]
for k,i in [(128,2),(32,3),(1152,6),(1056,7)]:
 for n,stop in [(19,key()),(38,0xffffffff),(66,key(k^160))]:
  step(key(),5)
  assert step(key(k),2)==mid
  for t in range(n):
   assert step(key(k))==tables[i][t]
  assert step(stop,14)==mid
  assert not read('fault')
print('PASS gait playback, release, port and timer writes:',tick,'frames')
for i in [4,5,8]:
 r=tables[i][gen.STARTS[i]:]
 for n,c in enumerate(zip(*r)):
  peak=max(abs(b-a) for a,b in zip(c,c[1:]+c[:1]))
  print('table',i,'M%02d'%(n+1),'S%d'%gen.PORTS[n],min(c),max(c),'span',max(c)-min(c),'peak',peak)
assert len(tables)==10
assert [len(t)-i for t,i in zip(tables,gen.STARTS)]==[100]*4+[75,75,30,30,75,160]
check=tables[9]
assert check[0]==check[79]==check[-1]==mid
for idx,row in enumerate(check):
 a,b=(1,4) if idx<80 else (2,5)
 assert all(v==mid[i] for i,v in enumerate(row) if i not in (a,b))
 assert 0<=row[a]-mid[a]==mid[b]-row[b]<=80
assert check[30][1]==mid[1]+80 and check[110][2]==mid[2]+80
for bad in (0x100,0x200,0x310,0xc10,0x840,0x800):
 step(key(),5)
 for _ in range(60): assert step(key(bad))==mid
step(key(),5)
for _ in range(24): assert step(key(0x300))==mid
assert read('phase')==2
for row in check:
 assert step(key(0x300))==row
 check_output(row)
for _ in range(220): assert step(key(0x300))==mid
assert read('phase')==2
for n,stop in [(30,key()),(110,0xffffffff),(34,key(0x410))]:
 step(key(),5)
 step(key(0x300),24)
 for row in check[:n]: assert step(key(0x300))==row
 prev=check[n-1]
 for _ in range(20):
  curr=step(stop)
  assert max(abs(a-b) for a,b in zip(prev,curr))<=5
  prev=curr
 assert curr==mid
for k,other,i in [(0x810,0x410,8),(0x410,0x810,4)]:
 for stop in (key(other),0xffffffff,key(16),key()):
  step(key(),5)
  step(key(k&0xc00),4)
  step(key(k),2)
  for row in playback(i)[:gen.STARTS[i]+25]: assert step(key(k))==row
  assert step(stop,16)==mid
  for _ in range(55): assert step(stop)==mid
  assert read('phase')==2
assert not read('fault')
print('PASS V24 calibrated stand, limits, fixed-cycle straight Trot and original reference, check command, one-shot lockout, interruption and return')

# Branch once from each live frame to simulate releasing the controller.
# Save/restore the firmware's data and bss before continuing the held input.
low,high=[struct.unpack('<12H',u.mem_read(addr(n),24)) for n in ('low_us','high_us')]
count=0
for i,buttons in enumerate(keys+[0x300]):
 step(key(),5)
 step(key(buttons),24 if buttons==0x300 else 2)
 for row in playback(i,2 if i in (4,5) else 1):
  assert step(key(buttons))==row
  saved=bytes(u.mem_read(0x20000000,0x800))
  previous=row
  for frame in range(20):
   current=step(key())
   assert all(l<=v<=h for l,v,h in zip(low,current,high))
   assert max(abs(x-y) for x,y in zip(current,previous))<=(5 if buttons==0x300 else 30)
   if read('phase')==2:break
   previous=current
  assert current==mid and read('phase')==2 and not read('fault')
  u.mem_write(0x20000000,saved)
  count+=1
 assert step(key(),20)==mid
assert count==1275+150
print('PASS release from each of',count,'frames returns to the V24 stance')

# Independent UI and command checks on the executable.
UP,DOWN,CLEAR,COMPARE=0x1001,0x4001,0x2001,0x1100
HEIGHT=0x4100
RIGHT_REF=0x2100
def current_step():
 return struct.unpack('<i',u.mem_read(addr('fine_step'),4))[0]
def bounded(prev,packet):
 row=step(packet)
 assert all(l<=v<=h for l,v,h in zip(low,row,high))
 assert max(abs(x-y) for x,y in zip(row,prev))<=2
 assert row[:7]==mid[:7] and row[9]==mid[9]
 return row
def tap(k,expected):
 prev=gen.adjusted(mid,current_step())
 assert step(key(),4)==prev
 for n in range(90):
  row=bounded(prev,key(k))
  assert row[:10]==mid[:10]
  if n<24:assert row==prev
  prev=row
 assert current_step()==expected and row==gen.adjusted(mid,expected)
 assert step(key(),3)==row
def front_compare(s):
 home=gen.adjusted(mid,s)
 old=gen.adjusted(gen.V11_MID,s)
 for duration,stop in [(24,key()),(32,0xffffffff),(80,key()),(70,key(0x410))]:
  prev=step(key(),4)
  assert prev==home
  for t in range(duration+45):
   row=step(key(0x8100) if t<duration else stop)
   assert row[6:]==home[6:] and row[::3]==home[::3]
   assert all(min(a,b)<=x<=max(a,b) for x,a,b in zip(row,old,home))
   assert max(abs(x-y) for x,y in zip(row,prev))<=2
   if t<24:assert row==home
   if t==duration-1 and duration>=70:assert row==old
   prev=row
  assert row==home and read('phase')==2 and current_step()==s
def compare(s):
 front_compare(s)
 home=gen.adjusted(mid,s)
 for chord,target in ((COMPARE,gen.REAR_COMPARE),(HEIGHT,gen.V12_MID),(RIGHT_REF,gen.V15_MID)):
  for length,stop in [(13,key()),(27,0xffffffff),(105,key()),(100,key(0x410)),(100,key(0x4001))]:
   prev=step(key(),3)
   assert prev==home
   for n in range(length):
    prev=bounded(prev,key(chord))
    if chord==RIGHT_REF:assert prev[:10]==mid[:10]
    if n<24:assert prev==home
    assert all(min(a,b)<=x<=max(a,b) for x,a,b in zip(prev,target,home))
   if length>=70:assert prev==target
   for _ in range(65):
    prev=bounded(prev,stop)
    if chord==RIGHT_REF:assert prev[:10]==mid[:10]
   assert prev==home and current_step()==s and read('phase')==2
for bad in (1,0x1000,0x2000,0x4000,0x1011,0x4101,0x1101):
 step(key(),4)
 for _ in range(45): assert step(key(bad))==mid
for k in (UP,DOWN,CLEAR,COMPARE,HEIGHT,RIGHT_REF):
 step(key(),4)
 assert step(key(k),24)==mid and step(key(),5)==mid
assert current_step()==0
compare(0)
assert gen.FINE_MAX==4
for delta,button in [(-1,DOWN),(1,UP)]:
 for n in range(1,6):tap(button,delta*min(n,4))
 tap(CLEAR,0)
for k,s in [(DOWN,-n) for n in range(1,5)]+[(UP,n) for n in range(-3,5)]:
 tap(k,s)
 compare(s)
 home=gen.adjusted(mid,s)
 assert home[:10]==gen.V15_MID[:10]
 for i,buttons in enumerate(keys+[0x300]):
  step(key(),4)
  step(key(buttons),24 if buttons==0x300 else 2)
  for row in playback(i,2 if i in (4,5) else 1):
   w=step(key(buttons))
   assert w==gen.adjusted(row,s)
   assert all(l<=v<=h for l,v,h in zip(low,w,high))
  assert step(key(),20)==home
  assert current_step()==s and read('phase')==2
 # A trim chord while in motion first returns to rest and cannot apply itself.
 step(key(0x410),72)
 assert step(key(DOWN),80)==home and current_step()==s
tap(CLEAR,0)
assert not read('fault')
print('PASS V24 rear comparisons (V10, V12, V15 right hind), interruption, nine trim settings, debounce, saturation, reset and playback of every frame')

LEFT,RIGHT,OFF,RESTORE=0x8200,0x2200,0x4200,0x1200
D,M,L=gen.YAW_DEFAULT,gen.YAW_MAX,gen.YAW_MIN
def steering():
 return struct.unpack('<i',u.mem_read(addr('yaw_delta'),4))[0]+D
def steer(button,expected):
 prev=steering()
 s=current_step()
 home=gen.adjusted(mid,s)
 assert step(key(),4)==home
 duration=20 if button in (LEFT,RIGHT) and expected==prev else 6
 for t in range(65):
  assert step(key(button))==home
  assert read('ack_left')==(0 if t<24 else max(0,duration+24-t))
  if t==24:
   assert reg(A+16)==1<<12 and reg(C+20)==1<<13
  if t==24+duration:
   assert reg(A+20)==1<<12 and reg(C+16)==1<<13
  assert steering()==(prev if t<24 else expected)
  assert current_step()==s and read('phase')==2
 assert step(key(),3)==home
assert steering()==D==18 and M==20 and L==-12
for target in (19,20,20,20,20):steer(LEFT,target)
steer(RESTORE,D)
steer(RIGHT,D-1)
steer(OFF,0)
steer(RESTORE,D)
print('PASS V24 START, five Square taps: 19 20 20 20 20, two short then three long; indicator GPIO writes and release')
for invalid in (0x0200,0x8000,0x4000,0x2000,0x1000,0x8210,0x8201,0x6200):
 assert step(key(),4)==mid
 for _ in range(45):assert step(key(invalid))==mid
 assert steering()==D
for k in (LEFT,RIGHT,OFF,RESTORE):
 assert step(key(),4)==mid and step(key(k),24)==mid
 assert step(0xffffffff)==mid and steering()==D
 assert step(key(k),40)==mid and steering()==D
steer(LEFT,D+1)
steer(OFF,0)
steer(RESTORE,D)
for k in (LEFT,RIGHT,OFF):
 step(key(),5)
 step(key(0x410),120)
 assert step(key(k),65)==mid and steering()==D
assert step(key(),4)==mid
for s in range(-4,5):
 tap(CLEAR,0)
 for t in range(1,abs(s)+1):tap(UP if s>0 else DOWN,t if s>0 else -t)
 home=gen.adjusted(mid,s)
 steer(OFF,0)
 for t in range(1,2-L):steer(RIGHT,max(-t,L))
 for n in range(L,M+1):
  if n>L:steer(LEFT,n)
  tables[4]=yaw[n]
  assert step(key(0x400),3)==home
  assert step(key(0x410),2)==home
  prev=home
  for row in playback(4,2):
   w=step(key(0x410))
   assert w==gen.adjusted(row,s) and all(l<=v<=h for l,v,h in zip(low,w,high))
   assert max(abs(a-b) for a,b in zip(w,prev))<=30
   prev=w
   if s==0:check_output(w)
  assert step(key(),16)==home and steering()==n
  if s==0 and n in (L,0,M):
   for i,k in enumerate(keys+[0x300]):
    if i==4:continue
    step(key(),4)
    step(key(k),24 if i==9 else 2)
    for row in playback(i):assert step(key(k))==row
    assert step(key(),20)==home and steering()==n
 steer(LEFT,M)
 steer(RESTORE,D)
tap(CLEAR,0)
assert steering()==D and not read('fault')
print('PASS V24 33 yaw x 9 height settings, zero trajectory, single tap, saturation, interruption, isolation and reset')
