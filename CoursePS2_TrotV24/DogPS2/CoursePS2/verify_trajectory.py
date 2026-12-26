from generate import *
import re, sys
def read_tables(path):
    data=path.read_text()
    return [[[int(v) for v in re.findall(r'\d+',line)] for line in table.strip().splitlines()]
            for table in re.findall(r'gait\d+\[\]\[12\]=\{(.*?)\};',data,re.S)]
def fk(row,i,origin=BASE):
    k=3*i
    roll,hip,knee=[angle+radians(.09*SIGNS[j]*(row[j]-origin[j])) for j,angle in enumerate(neutral[i],k)]
    assert abs(roll)<1e-9
    x=110*sin(hip)+131.8*sin(hip+knee)
    h=(139.3 if i<2 else 142.3)-110*cos(hip)-131.8*cos(hip+knee)
    return x,h+(RH_DROP_MM if i==3 else 0.)
here=Path.cwd()
def header_rows(p):
    return [list(map(int,line.split('{')[1].split('}')[0].split(',')))
            for line in p.read_text().splitlines() if '{' in line and '}' in line]

v18=read_tables(here/'USER/path.h')
before=[1500,1399,1557,1444,1712,1475,1611,1501,1473,1611,1534,1459]
assert V15_MID==before and MID==before[:10]+[1580,1533]
assert header_rows(here/'USER/stance.h')==[MID,REAR_COMPARE,V11_MID,V12_MID,before]+FINE
assert v18==paths()
variants=yaw_paths(v18)
flat=all_outputs(v18,variants)
assert header_rows(here/'BSP/limits_pwm.h')==[[f(col) for col in zip(*flat)] for f in (min,max)]
assert max(map(sum,flat))<=19500 and min(r[10] for r in flat)>=1337
print('Peak total pulse width including fine trim',max(map(sum,flat)),'us')
# Independent forward check with a polar representation of the two links.
def xyz(row):
    roll,hip,knee=[angle+radians(.09*sgn*(v-c)) for angle,sgn,v,c in
                    zip(neutral[3],(-1,1,-1),row[9:],BASE[9:])]
    length=sqrt(110**2+131.8**2+2*110*131.8*cos(knee))
    pitch=hip+atan2(131.8*sin(knee),110+131.8*cos(knee))
    f=length*cos(pitch)
    radius=hypot(f,73.5)
    theta=roll-atan2(73.5,f)
    return (length*sin(pitch),radius*sin(theta),-radius*cos(theta))
if len(sys.argv)>1:
    prev=Path(sys.argv[1])
    old=read_tables(prev/'USER/path.h')
    assert len(old)==len(v18)==10
    assert (prev/'USER/stance.h').read_bytes()==(here/'USER/stance.h').read_bytes()
    assert old==v18
    assert (prev/'BSP/limits_pwm.h').read_bytes()==(here/'BSP/limits_pwm.h').read_bytes()
    print('PASS V23 stance, limits, fine trims and all 10 baseline trajectories unchanged')
for s in range(-4,5):
    pose=adjusted(MID,s)
    assert pose[:10]==before[:10]
    dx,dy,dh=sub(xyz(pose),xyz(before))
    assert abs(dh+11+s)<.2 and abs(dx)<.25 and abs(dy)<.01
print('PASS V16 right hind 11 mm correction and fine settings')
assert (LOOP,PERIOD)==(190,75)
metrics={}
for idx in (SLOW,LONG,BACK):
    rows=v18[idx]
    loop=STARTS[idx]
    assert loop==(190 if idx==SLOW else 0) and len(rows)==loop+75
    print({SLOW:'R1 reference',LONG:'L1 forward',BACK:'L1 reverse'}[idx])
    spans=[]
    for i,name in enumerate(('FL','FR','HL','HR')):
        x,h=zip(*(fk(r,i) for r in rows[loop:]))
        span=max(x)-min(x)
        print(name,'x endpoints %6.2f %6.2f mm, x span %.2f mm, peak height %.2f mm'%(min(x),max(x),span,max(h)))
        target=(32 if i<2 else 24) if idx==SLOW else (46 if i<2 else 34.56)
        assert abs(max(h)-target)<.35
        stance=[b-a for a,b,z,z1 in zip(x,x[1:]+x[:1],h,h[1:]+h[:1]) if abs(z)<.13 and abs(z1)<.13]
        assert len(stance)>=40 and (-1 if idx==BACK else 1)*sum(stance)<-25
        metrics[idx,i]=(span,max(h))
        spans.append(span)
        lifted=[z>1.0 for z in h]
        assert sum(1 for a,b in zip(lifted,lifted[1:]+lifted[:1]) if b and not a)==1
    assert abs(spans[0]-spans[1])<.5 and abs(spans[2]-spans[3])<.5
    assert next({i for i in range(4) if fk(r,i)[1]>1} for r in rows if max(fk(r,i)[1] for i in range(4))>1)<={0,3}
    for r in rows:
        lifted={i for i in range(4) if fk(r,i)[1]>.5}
        assert lifted<={0,3} or lifted<={1,2}
for i in range(4):
    assert metrics[LONG,i]==metrics[BACK,i]
    assert abs(metrics[LONG,i][0]/metrics[SLOW,i][0]-1.2)<.01
assert v18[BACK]==[v18[LONG][(BACK_PHASE-j)%PERIOD] for j in range(PERIOD)]
print('PASS 75 frames per stride, opposite stance displacement, same peak and span. CAD values, not physical measurements.')

def foot(row,i):
    k=3*i
    r,a,b=[ang+radians(.09*SIGNS[j]*(row[j]-BASE[j])) for j,ang in enumerate(neutral[i],k)]
    c=feet[i][1]-copysign(27,feet[i][1])
    f=110*cos(a)+131.8*cos(a+b)
    x=stand[i][0]+110*sin(a)+131.8*sin(a+b)
    y=c*cos(r)+f*sin(r)+copysign(27,c)
    h=(139.3 if i<2 else 142.3)+c*sin(r)-f*cos(r)
    return complex(x,y),h+(RH_DROP_MM if i==3 else 0.)
# Recover body yaw from the change of the diagonal support vector while
# FR and LH are planted (ticks 2..35). This is a kinematic check only.
last=-10
for step,rows in variants.items():
    assert len(rows)==75
    heights=[max(foot(row,i)[1] for row in rows) for i in range(4)]
    spans=[]
    for i in range(4):
        xs=[foot(r,i)[0].real for r in rows]
        spans.append(round(max(xs)-min(xs),2))
    print('Spans FL FR HL HR',spans)
    if step:assert (spans[1]-spans[0])*step>0 and (spans[3]-spans[2])*step>0
    target=[46,46,34.41,34.41] if step>16 else [46,46,34.56,34.56]
    assert max(abs(x-y) for x,y in zip(heights,target))<.6
    for row in rows:
        lifted={i for i in range(4) if foot(row,i)[1]>.55}
        assert lifted<={0,3} or lifted<={1,2}
    diag=[foot(r,1)[0]-foot(r,2)[0] for r in rows]
    ratio=diag[2]/diag[35]
    recovered=degrees(atan2(ratio.imag,ratio.real))*75/33
    assert abs(recovered-step*YAW_STEP_DEG)<.25 and recovered>last
    last=recovered
    print('Step %+d, commanded yaw %+.2f, recovered from nominal support coordinates %+.3f deg/stride, lifts'% (step,step*YAW_STEP_DEG,recovered),[round(h,2) for h in heights])
print('PASS. Zero, monotonic yaw response, diagonal support and lift in geometric model. Open loop only.')
