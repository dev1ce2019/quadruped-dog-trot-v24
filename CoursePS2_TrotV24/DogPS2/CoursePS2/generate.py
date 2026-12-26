"""Walk and trot, 50 Hz. Report geometry; provisional servo directions."""
from math import *
from pathlib import Path
root=Path(__file__).resolve().parent
V9_BASE=[1500]*12
# M11/S22 right rear pitch: one tooth forward on 24-tooth spline.
M11_TRIM_US=round((360/24)/.09)
V9_BASE[10]+=M11_TRIM_US
V9_BASE[3],V9_BASE[6],V9_BASE[9]=1444,1611,1611
PORTS=[1,5,9,6,10,2,13,17,21,18,22,14]
# Group CAD, FL/FR/HL/HR. Signed roll convention: + is left on both sides.
# Front/rear roll polarity is provisional, verify unloaded.
SIGNS=[1,-1,1, 1,1,-1, -1,-1,1, -1,1,-1]
feet=[(73.8,91.2),(73.8,-91.2),(-100.7,100.5),(-100.7,-100.5)]
def rot(p,a):
    x,y=p
    return (x*cos(a)-y*sin(a),x*sin(a)+y*cos(a))
def sub(a,b):return tuple(x-y for x,y in zip(a,b))
def add(a,b):return tuple(x+y for x,y in zip(a,b))
def mul(a,k):return tuple(x*k for x in a)
def ease(u):
    u=min(1,max(0,u))
    return u*u*(3-2*u)
def ik(i,p,h):
    # Roll axis lateral position 27 mm from centre. Equivalent offset
    # includes the foot's lateral overhang. Subtract the CAD neutral solution.
    side=1 if i%2==0 else -1
    x=p[0]-(114.9 if i<2 else -114.9)
    y=p[1]-side*27
    c=feet[i][1]-side*27
    z=(139.3 if i<2 else 142.3)-h
    f=sqrt(z*z+y*y-c*c)
    roll=atan2(y,z)-atan2(c,f)
    a,b=110,131.8
    knee=acos((x*x+f*f-a*a-b*b)/(2*a*b))
    hip=atan2(x,f)-atan2(b*sin(knee),a+b*cos(knee))
    return roll,hip,knee
neutral=[ik(i,p,0) for i,p in enumerate(feet)]
def edges(points):
    m=mul(tuple(map(sum,zip(*points))),1/len(points))
    pts=sorted(points,key=lambda p:atan2(*sub(p,m)[::-1]))
    for a,b in zip(pts,pts[1:]+pts[:1]):
        dx,dy=sub(b,a)
        yield a,mul((-dy,dx),1/hypot(dx,dy))
def dot(a,b):return sum(x*y for x,y in zip(a,b))
FRONT_LIFT = 32  # mm, V16 R1 + Up reference
FRONT_REACH = 12
LONG_SCALE=1.20
LONG_REACH=21.0  # tuned with the earlier return below to scale the full span
LONG=4           # L1 + Up
YAW_STEP_DEG=0.5 # degrees per stride, positive to the left
YAW_MIN=-12      # retain the V20 right endpoint (-6 degrees)
YAW_MAX=20       # four additional left half steps, up to +10 degrees
YAW_DEFAULT=18   # V22 default + two R2 + Square presses, also on restore
V21_LEFT_DEG=8.0
BACK=5           # L1 + Down
BACK_PHASE=39    # reverse from double support, FL/HR lift first
HIGH_FRONT_MM=46.0
HIGH_REAR_MM=34.56
RUN_LIMIT=54
PREP=40       # four feet down, 0.8 s
PERIOD=75     # one full stride in 75 frames (1.5 s) for both forward commands
LOOP=PREP+2*PERIOD  # V17 R1 reference only
SLOW=8        # zero-based table index, R1 + Up
CHECK=9       # L2 + R2, one shot
STARTS=[PREP]*4+[0,0,PREP,PREP,LOOP,0]
# Retain the original stance geometry and the V9 hardware reference.
stand=[(114.9 if i<2 else -114.9,q[1]) for i,q in enumerate(feet)]
# Suspended V9 stance: difference in sole-to-table clearance, left minus
# right, for each axle. Positive h moves a foot UP (larger clearance).
GAPS_MM=(-5.0,3.5)
def level_trim(gaps):
    # Split the discrepancy equally, keeping each pair's average height.
    # Compute joint deltas at constant x/y. Round the difference once.
    # These are servo zero trims: do not add them again as swing heights.
    corrections=[]
    for i,q in enumerate(stand):
        h=gaps[i//2]*(.5 if i%2 else -.5)
        for j,(old,new) in enumerate(zip(ik(i,q,0.),ik(i,q,h))):
            corrections.append(SIGNS[3*i+j]*round(degrees(new-old)/.09))
    assert corrections[::3]==[0]*4
    return corrections
LEVEL_US=level_trim(GAPS_MM)
V10_BASE=[v+d for v,d in zip(V9_BASE,LEVEL_US)]

# V10, unloaded: LH minus RH. x is forward, h is clearance above the table.
# Use a local frame at the pair's current midpoint. Never impose a common
# fore/aft shift. The actual sagittal inclinations were not measured.
REAR_DIFF_MM=(-20.,4.)
def rear_trim(diff):
    result=[0]*6
    for i,side in ((2,.5),(3,-.5)):
        q=stand[i]
        measured=ik(i,add(q,(side*diff[0],0)),side*diff[1])
        target=ik(i,q,0)
        for j,(a,b) in enumerate(zip(measured,target)):
            result.append(SIGNS[3*i+j]*round(degrees(b-a)/.09))
    assert result[::3]==[0]*4
    return result
REAR_US=rear_trim(REAR_DIFF_MM)
V11_BASE=[v+d for v,d in zip(V10_BASE,REAR_US)]
# V11 stand: measured FL minus FR, positive forwards. No height correction.
FRONT_GAP_MM=20.0
def front_trim(gap):
    delta=[0]*12
    for i,x in enumerate((gap/2,-gap/2)):
        q=stand[i]
        measured=ik(i,add(q,(x,0)),0)
        for k,(a,b) in enumerate(zip(measured,ik(i,q,0)),3*i):
            delta[k]=SIGNS[k]*round(degrees(b-a)/.09)
    return delta
FRONT_US=front_trim(FRONT_GAP_MM)
V12_BASE=[a+b for a,b in zip(V11_BASE,FRONT_US)]
# Freeze the V15 default calibration. V15 Walk uses a 1343 us S22 floor
# in two swing samples. Reproduce these before translating the right foot.
HEIGHT_US=[0]*7+[-6,-9,0,-6,-9]
BASE=[a+b for a,b in zip(V12_BASE,HEIGHT_US)]
S22_MIN_US=1337
S22_FLOOR=1343
# Reconstruct the V15 right sole from its rounded pulse widths, including
# V15's two limited Walk samples, before moving it vertically in body axes.
RH_DROP_MM=11.
def right_foot(row):
    roll,hip,knee=[a+radians(.09*SIGNS[k]*(row[k]-BASE[k]))
                   for k,a in enumerate(neutral[3],9)]
    x=110*sin(hip)+131.8*sin(hip+knee)
    f=110*cos(hip)+131.8*cos(hip+knee)
    c=feet[3][1]+27
    y=c*cos(roll)+f*sin(roll)
    z=f*cos(roll)-c*sin(roll)
    return (-114.9+x,y-27),142.3-z
def lower_right(row,drop=RH_DROP_MM):
    p,h=right_foot(row)
    target=ik(3,p,h-drop)
    return row[:9]+[BASE[k]+SIGNS[k]*round(degrees(a-b)/.09)
                    for k,(a,b) in enumerate(zip(target,neutral[3]),9)]
def adjusted(row,step):
    assert -FINE_MAX<=step<=FINE_MAX
    return [v+d for v,d in zip(row,FINE[step+FINE_MAX])]
def pwm(points,heights):
    row=[]
    for i,q in enumerate(points):
        for a,b in zip(ik(i,q,heights[i]),neutral[i]):
            k=len(row)
            row.append(BASE[k]+SIGNS[k]*round(degrees(a-b)/.09))
    return row
V15_MID=pwm(stand,[0.]*4)
MID=lower_right(V15_MID)
# Fine control follows the previous button directions for the right hind
# leg only. Apply small stand-based joint offsets to the translated paths.
FINE_MAX=4
FINE=[list(sub(lower_right(V15_MID,RH_DROP_MM+s),MID))
      for s in range(-FINE_MAX,FINE_MAX+1)]
assert all(v[:10]==[0]*10 for v in FINE)
# Front comparison keeps the current rear calibration, including fine trim.
V11_MID=[v-d for v,d in zip(MID,FRONT_US)]
V12_MID=[v-d for v,d in zip(V15_MID,HEIGHT_US)]
# Legacy rear references are fixed poses with the same V12 front.
REAR_COMPARE=[v-d for v,d in zip(V12_MID,REAR_US)]
def all_outputs(tables,variants):
    rows=[MID,V11_MID]+sum(tables,[])
    rows.extend(row for s,variant in variants.items() if s for row in variant)
    return [REAR_COMPARE,V12_MID,V15_MID]+[adjusted(row,s) for s in range(-FINE_MAX,FINE_MAX+1) for row in rows]
def arc_foot(q,S,Y,d):
    # Body coordinates in mm, x forward and y left. Integrate constant
    # forward and angular velocity over the signed fraction of a stride.
    theta=radians(Y)
    turn=theta*d
    return add(rot(q,turn),(S*sin(turn)/theta,S*(1-cos(turn))/theta))
def keep_limits(rows):
    # Restrict rounding at knee peaks to V18 limits, including every RH trim.
    # V20 high trims can need 3 us at a knee peak. Keep the output
    # within the V18 envelope including the full right rear trim range.
    for j,row in enumerate(rows):
        for k,v in enumerate(row):
            if k==2:row[k]=min(v,1826)
            if k==5:row[k]=max(v,1205)
            if k==11:row[k]=max(v,1284-min(t[11] for t in FINE))
            if j:
                prev=rows[j-1][k]
                row[k]=min(prev+30,max(prev-30,row[k]))
            assert abs(row[k]-v)<=3
def build(S,Y,H,N,trot,long_step=False):
    forward=trot and S>0
    assert forward or not long_step
    # At the extra left trims, place the outer front knee peak slightly
    # later in swing to retain its clearance without exceeding the S2 limit.
    extra_left=long_step and Y>V21_LEFT_DEG
    if forward:
        assert N==PERIOD
        if long_step:
            S*=LONG_SCALE
            # Above 3 degrees, keep outer stride near V19's maximum by
            # reducing centre travel by ~100 mm * radians(extra yaw).
            S-=1.8*max(0.,abs(Y)-3.)
            H=HIGH_REAR_MM
            if extra_left:
                # Keep S21 and S2 inside the former knee window and reserve
                # the full S22 fine adjustment. Never alter a V21 setting.
                S-=.4*(Y-V21_LEFT_DEG)
                H-=.15
        ramp_frames=0 if long_step else 2*PERIOD
        N+=ramp_frames
    swing=.40 if forward else (.45 if trot else .225)
    offsets=(0,.5,.5,0) if trot else (.5,0,.75,.25)
    if forward:
        offsets=(.5,0,0,.5)  # FL and HR take the first swing
    points=[]; constraints=[]; shifts=[(0.,0.)]*N
    # Use the same stance for translations and rotations. CAD feet only calibrate IK.
    for j in range(N):
        phase=(j%PERIOD)/PERIOD if forward else j/N
        ramp=.15+.85*ease(j/ramp_frames) if forward and not long_step else 1.
        p=[]; heights=[]
        for i,q in enumerate(stand):
            t=(phase+offsets[i]+swing/2+.5)%1-.5
            u=min(1,max(0,t/swing+.5))
            if forward and i<2:
                # Redistribute at most 3.5% of a swing. Advance near the apex,
                # giving the high-rate hip sweep more time. No stance change.
                lead=.035*ease((u-.26)/.18)*ease((.80-u)/.36)
                u+=lead
                t+=lead*swing
            d=u**3*(10-15*u+6*u*u)-.5-t
            if long_step and Y:
                p.append(arc_foot(q,S,Y,d))
            else:
                p.append(add(rot(q,radians(Y*d)),(S*d*ramp,0)))
            if forward and i<2:
                if long_step:
                    # Keep V17 horizontal timing. Delay the vertical apex by
                    # the same phase offset as the horizontal lead to stay
                    # within the knee travel and the 30 us/frame speed limit.
                    w=u-(2.8 if extra_left and i==1 else 2)*lead
                    v=4*w*(1-w)
                    heights.append(HIGH_FRONT_MM*v*v)
                    reach=LONG_REACH*ease((u-.12)/.62)*ease((1-u)/.38)
                else:
                    v=4*u*(1-u)
                    heights.append(FRONT_LIFT*v*v)
                    reach=FRONT_REACH*(ease((u-.25)/.55)*ease((1-u)/.20))
                p[-1]=add(p[-1],(reach*ramp,0))
            else:
                heights.append(H*64*(u*(1-u))**3)
        if forward and not long_step:
            # Short diagonal steps first. Preserve clearance as stride grows.
            heights=[h*(.65+.35*ramp) for h in heights]
        points.append((p,heights))
        if not trot:constraints.append([(n,10-dot(sub((-26.6,0),a),n)) for a,n in edges([q for q,h in zip(p,heights) if h<1e-7])])
    for _ in range(0 if trot else 180):
        for j,c in enumerate(constraints):
            v=mul(add(shifts[j-1],shifts[(j+1)%N]),.499)
            for n,d in c:v=add(v,mul(n,max(0,d-dot(v,n))))
            shifts[j]=v
    rows=[]
    for (p,h),v in zip(points,shifts):
        rows.append(pwm([sub(q,v) for q in p],h))
    margin=None if trot else min(dot(v,n)-d+10 for v,c in zip(shifts,constraints) for n,d in c)
    # Both L1 straight directions run one steady cycle starting on frame 0.
    first,h0=points[0]
    assert max(h0)<1e-7
    start=[sub(q,shifts[0]) for q in first]
    prep=[pwm([add(q,mul(sub(t,q),ease(j/PREP))) for q,t in zip(stand,start)],[0.]*4)
          for j in range(0 if long_step else PREP)]
    # Keep the V6 support solution. Take alternate samples at 50 Hz.
    if not forward:
        assert N%2==0
        rows=rows[::2]
        # Only in mid-swing of the right hind leg during Walk. Back off the
        # added hip and knee trim together, never beyond the original V12 row.
        for j,row in enumerate(rows):
            delta=S22_FLOOR-row[10]
            if delta>0:
                assert not trot and points[2*j][1][3]>15 and delta<=-HEIGHT_US[10]
                row[10]+=delta
                row[11]+=round(delta*HEIGHT_US[11]/HEIGHT_US[10])
    rows=prep+rows
    rows=[lower_right(row) for row in rows]
    if long_step and Y:keep_limits(rows)
    peak=max(abs(x-y) for r in rows for x,y in zip(r,BASE))
    raw=max(abs(x-1500) for r in rows for x in r)
    start_index=0 if long_step else (LOOP if forward else PREP)
    pairs=zip(rows,rows[1:]+[rows[start_index]])
    jump=max(abs(a-b) for x,y in pairs for a,b in zip(x,y))
    assert (long_step or rows[0]==MID) and jump<=RUN_LIMIT
    if forward:
        assert jump<=(30 if long_step else 24)
        assert all(1294<=r[1]<=1618 and 1493<=r[4]<=1817 for r in rows)
    print(S,Y,H,peak,raw,jump,max(map(sum,rows)),margin)
    assert (trot or margin>9.9) and max(map(sum,rows))<=19500
    return rows


specs=[(72,0,30),(-72,0,30),(0,24,30),(0,-24,30),(50,0,24),None,(0,20,24),(0,-20,24)]
def front_check():
    # Unloaded only. Compare hip pitch, then knees, mirrored in pairs.
    rows=[]
    for left,right in ((1,4),(2,5)):
        for j in range(80):
            delta=round(80*ease(j/30)*ease((70-j)/30))
            row=MID.copy()
            row[left]+=delta
            row[right]-=delta
            rows.append(row)
    return rows
def paths():
    tables=[]
    for i,args in enumerate(specs):
        if i==BACK:
            tables.append([tables[LONG][(BACK_PHASE-j)%PERIOD] for j in range(PERIOD)])
        else:
            tables.append(build(*args,PERIOD if i==LONG else (60 if i>=4 else 200),i>=4,long_step=i==LONG))
    tables.append(build(*specs[LONG],PERIOD,True))
    tables.append(front_check())
    assert len(tables)==len(STARTS) and tables[CHECK][-1]==MID
    assert len(tables[SLOW])==LOOP+PERIOD
    for k in (LONG,BACK):
        assert len(tables[k])==PERIOD and STARTS[k]==0
        prev=MID
        for j,row in enumerate(tables[k]+[tables[k][0]]):
            peak=max(abs(a-b) for a,b in zip(prev,row))
            assert peak<=30 or j<2
            prev=row if peak<=30 else [a+int((b-a)*30/peak) for a,b in zip(prev,row)]
    return tables
def yaw_paths(tables):
    assert YAW_MIN<=YAW_DEFAULT<=YAW_MAX
    S,_,H=specs[LONG]
    variants={s:(build(S,s*YAW_STEP_DEG,H,PERIOD,True,True) if s else tables[LONG])
              for s in range(YAW_MIN,YAW_MAX+1)}
    for rows in variants.values():
        assert len(rows)==PERIOD
        prev=MID
        for j,row in enumerate(rows+[rows[0]]):
            peak=max(abs(a-b) for a,b in zip(prev,row))
            assert peak<=30 or j<2
            prev=row if peak<=30 else [a+int((b-a)*30/peak) for a,b in zip(prev,row)]
    return variants
if __name__=='__main__':
    print('V24 L1 forward left bias deg/stride',YAW_DEFAULT*YAW_STEP_DEG)
    tables=paths()
    variants=yaw_paths(tables)
    allrows=all_outputs(tables,variants)
    # Prevent future edits from widening any V20 servo window.
    v20_low=[1271,1294,1411,1301,1493,1205,1414,1395,1267,1461,1379,1284]
    v20_high=[1643,1618,1826,1673,1817,1621,1774,1696,1689,1796,1698,1765]
    assert all(lo<=v<=hi for row in allrows for lo,v,hi in zip(v20_low,row,v20_high))
    assert all(max(abs(v-1500),abs(v-BASE[i]),abs(v-V12_BASE[i]),abs(v-V11_BASE[i]),abs(v-V10_BASE[i]),abs(v-V9_BASE[i]))<=333 for r in allrows for i,v in enumerate(r))
    assert min(r[10] for r in allrows)>=S22_MIN_US
    assert max(map(sum,allrows))<=19500
    with open('USER/stance.h','w') as f:
        print('static const u16 midpose[12]={'+','.join(map(str,MID))+'};',file=f)
        print('static const u16 rear_compare[12]={'+','.join(map(str,REAR_COMPARE))+'};',file=f)
        print('static const u16 v11_pose[12]={'+','.join(map(str,V11_MID))+'};',file=f)
        print('static const u16 v12_pose[12]={'+','.join(map(str,V12_MID))+'};',file=f)
        print('static const u16 v15_pose[12]={'+','.join(map(str,V15_MID))+'};',file=f)
        print('#define FINE_MAX',FINE_MAX,file=f)
        print('static const signed char fine_us[][12]={',file=f)
        for row in FINE:print('{'+','.join(map(str,row))+'},',file=f)
        print('};',file=f)
    with open('BSP/limits_pwm.h','w') as g:
        for label,fn in [('low_us',min),('high_us',max)]:
            print('static const u16 '+label+'[12]={'+','.join(str(fn(c)) for c in zip(*allrows))+'};',file=g)
    with open('USER/path.h','w') as f:
        print('#define PREP_FRAMES',PREP,file=f)
        print('#define RUN_LIMIT_US',RUN_LIMIT,file=f)
        print('#define LONG_CMD',LONG+1,file=f)
        print('#define BACK_CMD',BACK+1,file=f)
        print('#define SLOW_CMD',SLOW+1,file=f)
        print('#define CHECK_CMD',CHECK+1,file=f)
        print('#define YAW_MIN',YAW_MIN,file=f)
        print('#define YAW_MAX',YAW_MAX,file=f)
        print('#define YAW_DEFAULT',YAW_DEFAULT,file=f)
        print('static const u16 loop_start[]={'+','.join(map(str,STARTS))+'};',file=f)
        for i,rows in enumerate(tables):
            print('static const u16 gait%d[][12]={'%i,file=f)
            for row in rows:print('{'+','.join(map(str,row))+'},',file=f)
            print('};',file=f)
        print('static const u16 (*const paths[])[12]={'+','.join('gait%d'%i for i in range(len(tables)))+'};',file=f)
        print('static const u16 periods[]={'+','.join(str(len(t)) for t in tables)+'};',file=f)
        names=[]
        for step,rows in variants.items():
            if step==0:
                names.append('gait%d'%LONG)
                continue
            name='yaw_'+('left' if step>0 else 'right')+str(abs(step))
            names.append(name)
            print('static const u16 '+name+'[][12]={',file=f)
            for row in rows:print('{'+','.join(map(str,row))+'},',file=f)
            print('};',file=f)
        print('static const u16 (*const yaw_paths[])[12]={'+','.join(names)+'};',file=f)


