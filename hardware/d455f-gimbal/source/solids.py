"""FrogBot F02 / dimensions mm; assembly frame +X viewer right, +Y aft, +Z up."""
import json,math
from pathlib import Path
import cadquery as cq
import trimesh as tm
import numpy as np
D=Path(__file__).resolve().parents[1]
P=json.loads((D/'source/design.json').read_text())
T=P['adapter_center_thickness']; S=math.tan(math.radians(P['slope_deg']))
X,Y=P['head_pitch_x']/2,P['head_pitch_y']/2
H,F=P['axis_z'],P['axis_y']
W=cq.Workplane
def pad(w,l,h,z,r,xy=(0,0)):
    return W('XY',origin=(*xy,z)).box(w,l,h,centered=(True,True,False)).edges('|Z').fillet(r)
def bore(x,y,z,d,h):
    return W('XY',origin=(x,y,z)).circle(d/2).extrude(h)
def cutcord(obj):
    return obj.cut(pad(24,27,90,-60,5,(-37,-10)))
def rounded(obj,r):
    return obj.edges().fillet(r)
def cutfix(obj):
    for x in [-X,X]:
        for y in [-Y,Y]:
            obj=obj.cut(bore(x,y,-1,4.6,10)).cut(bore(x,y,3.2,9.4,6))
    return obj
def adapter():
    # intentionally blank underside except for prototype slots and harness
    slope=W('YZ',origin=(-112,0,0)).polyline([(-50,-60),(50,-60),(50,-T+50*S),(-50,-T-50*S)]).close().extrude(224)
    b=pad(182,68,50,-50,15).cut(slope).edges('>Z').fillet(1.5).edges('<Z').fillet(1)
    for x in [-X,X]:
        for y in [-Y,Y]:
            b=b.cut(bore(x,y,-7.5,5.6,9))
    for x in [-P['vehicle_slot_pitch']/2,P['vehicle_slot_pitch']/2]:
        for z,l,w in [(-55,20,5.6),(-4.6,26.4,12)]:
            b=b.cut(W('XY',origin=(x,0,z)).slot2D(l,w,90).extrude(60))
    return cutcord(b)
def deck():
    q=pad(178,64,6.5,0,14).edges('>Z').fillet(2.5).edges('<Z').fillet(.7)
    return cutfix(cutcord(q))
def move(q,angle):
    return q.rotate((0,0,0),(1,0,0),-angle).translate((0,F,H))
def pivot(q):
    return q.cut(W('YZ',origin=(-100,0,0)).circle(2.72).extrude(200))
def back(w):
    q=W('XZ',origin=(0,20.5,0)).rect(w,27).extrude(6).edges('|Y').fillet(6.5 if w<140 else 2.5)
    q=q.edges().fillet(.85)
    for x in [-P['camera_hole_pitch']/2,P['camera_hole_pitch']/2]:
        q=q.cut(W('XZ',origin=(x,24,0)).slot2D(9,4.5).extrude(12))
    return q
def fixed():
    a=P['A_pitch_deg']
    # Flared web meets the rear of the crossbar. Front edge kept behind the camera.
    web=W('YZ',origin=(-28,0,0)).polyline([(7,5),(30,5),(17,35),(13,33)]).close().extrude(56)
    # limit web to rear of seating surface
    front=move(W('XY').box(130,100,130).translate((0,-35.5,0)),a)
    web=web.cut(front)
    web=web.edges('|X and >Y').fillet(3.0)
    obj=deck().union(move(back(127),a)).union(web)
    return obj
def stand():
    obj=deck()
    for s in [-1,1]:
        x=74.6 if s>0 else -83.6
        ear=(W('YZ',origin=(x,F,H)).moveTo(-24,5-H).lineTo(-12.5,3.8)
             .threePointArc((0,13.07),(12.5,3.8)).lineTo(28,5-H).close().extrude(9))
        ear=ear.edges('not |X').fillet(1.55)
        obj=obj.union(ear)
        obj=obj.cut(W('YZ',origin=(x-1,F,H)).circle(2.75).extrude(12))
        obj=obj.cut(W('YZ',origin=(s*82.6,F,H)).circle(8.1).extrude(s*4))
    return obj
def cradle():
    q=back(148)
    for s in [-1,1]:
        x=66 if s>0 else -74
        arm=(W('YZ',origin=(x,0,0)).moveTo(18,-13.45).lineTo(-1.4,-10.92)
           .threePointArc((-11,0),(-1.4,10.92)).lineTo(18,13.45).close().extrude(8))
        arm=arm.edges('not |X').fillet(.9)
        q=q.union(arm)
        q=q.cut(W('YZ',origin=(s*65,0,0)).polygon(6,8.35/math.cos(math.pi/6)).extrude(s*5.25))
    return pivot(q)
lo,hi=P['lower_thickness'],P['upper_thickness']
# Keep the original 00 and head openings. Only the riser plates need
# a narrower passage between the two front counterbores.
slot=pad(16,24,max(lo,hi)+2,-1,4,(min(P['column_centers']),-8))
plate_walls={}
def bridge(bottom):
    t=lo if bottom else hi
    q=pad(178,64,t,0,14).edges('>Z or <Z').fillet(1.25)
    q=q.cut(slot)
    walls=[]
    if bottom:
        q=cutfix(q)
    else:
        for x in [-X,X]:
            for y in [-Y,Y]:
                q=q.cut(bore(x,y,t-7.5,5.6,8))
    for center in P['column_centers']:
        for u,y in P['column_bolts']:
            x=u+center
            q=q.cut(bore(x,y,-1,4.6,t+2))
            seat=bore(x,y,-1 if bottom else t-3.4,9.2,4.4)
            walls.append(slot.val().distance(seat.val()))
            q=q.cut(seat)
    assert min(walls) >= 2.0-1e-6, ('cable opening to M4 seat', walls)
    plate_walls['R1_Foot' if bottom else 'R2_Cap']=round(min(walls),3)
    return q
def pillar(lift):
    h=lift-lo-hi
    # A tapered rounded rectangle with a continuous concealed cable path.
    def ring(w,d,z):
        r=12
        q=pad(w,d,1,z,r)
        return q.faces('<Z').val().outerWire()
    ws=[ring(40,57,0)]
    for i in range(25):
        k=math.sin(math.pi*i/24)**2
        ws.append(ring(40-7*k,57-5*k,8+(h-16)*i/24))
    ws.append(ring(40,57,h))
    q=W('XY').newObject([cq.Solid.makeLoft(ws,ruled=True)])
    q=q.cut(pad(20,30,h+4,-2,4,(0,-6)))
    for x,y in P['column_bolts']:
        for z in [-1,h-7.5]:q=q.cut(bore(x,y,z,5.6,8.5))
    # Two shallow witness grooves at each end.
    for z in [3.2,h-4.6]:
        q=q.cut(pad(46,64,1.4,z,12).cut(pad(38.4,55.4,3.4,z-1,11.2)))
    return q
parts={'00_Slope_shoe':adapter(),'A1_Fixed_head':fixed(),'B1_Fork':stand(),'B2_Tilt_carrier':move(cradle(),P['B_pitch_deg']),
       'R1_Foot':bridge(True),'R2_Cap':bridge(False)}
for h in P['lifts']:parts['R'+str(h)+'_Column']=pillar(h)
report={'inputs':P,'min_slot_to_counterbore_mm':plate_walls,'parts':{},'configurations':[]}
for name,q in parts.items():
    assert len(q.solids().vals())==1 and q.val().isValid(),name
    cq.exporters.export(q,str(D/'parts'/f'{name}.step'))
    cq.exporters.export(q,str(D/'parts'/f'{name}.stl'),tolerance=.035,angularTolerance=.09)
    m=tm.load(D/'parts'/f'{name}.stl')
    print(name, m.extents,m.is_volume,len(m.split(only_watertight=False)),flush=True)
    assert m.is_volume and len(m.split(only_watertight=False))==1
    report['parts'][name]={'size_mm':m.extents.round(3).tolist(),'volume_cm3':round(m.volume/1000,2),'closed':bool(m.is_volume)}
def solid(name):
    return tm.load(D/'parts'/f'{name}.stl')
def at(m,x,z):
    return m.copy().apply_translation([x,0,z])
def trans(a):
    M=tm.transformations.rotation_matrix(-math.radians(a),[1,0,0]);M[:3,3]=[0,F,H];return M
def overlaps(a,b):
    if np.any(np.minimum(a.bounds[1],b.bounds[1])<np.maximum(a.bounds[0],b.bounds[0])):return 0.
    return round(float(tm.boolean.intersection([a,b],engine='manifold').volume),5)
shoe=solid('00_Slope_shoe');fixed=solid('A1_Fixed_head');fork=solid('B1_Fork')
swing=solid('B2_Tilt_carrier').apply_transform(np.linalg.inv(trans(P['B_pitch_deg'])))
cam=tm.creation.box(extents=[124,29,29])
def beam(mesh,delta=0):
    p=mesh.vertices-np.array(P['lidar_xyz_ground'])+[0,0,P['adapter_top_above_ground']]
    r=np.linalg.norm(p[:,:2],axis=1)
    low=np.tan(math.radians(P['lidar_lower_deg']+delta))*r-p[:,2]
    high=np.tan(math.radians(P['lidar_upper_deg']))*r-p[:,2]
    return {'below_lower_edge_mm':round(float(low.min()),3),
            'vertices_inside_scan_band':bool(np.any((low<=0)&(high>=0)))}
for lift in P['lifts']:
    column=solid('R'+str(lift)+'_Column')
    stack={'shoe':shoe,'foot':solid('R1_Foot'),'cap':at(solid('R2_Cap'),0,lift-hi)}
    for x in P['column_centers']:stack['column'+str(x)]=at(column,x,lo)
    assert np.isclose(stack['cap'].bounds[1,2],lift)
    assert abs(column.extents[2]+lo+hi-lift)<.001
    for k,head in [('A',fixed),('B',fork)]:
        parts3d=dict(stack,head=at(head,0,lift))
        hits={}
        for i,(n,u) in enumerate(parts3d.items()):
            for m,v in list(parts3d.items())[:i]:
                hits[m+' vs '+n]=overlaps(u,v)
        sweep=[]
        for angle in ([P['A_pitch_deg']] if k=='A' else range(26)):
            b=at(cam.copy().apply_transform(trans(angle)),0,lift)
            moving={'camera':b}
            if k=='B':
                arm=at(swing.copy().apply_transform(trans(angle)),0,lift)
                moving['carrier']=arm
            c=hits.copy()
            for n,u in moving.items():
                for m,v in parts3d.items():c[m+' vs '+n]=overlaps(u,v)
            if k=='B':c['carrier vs camera']=overlaps(b,arm)
            assert max(c.values())<.01,(k,lift,angle,c)
            g={n:beam(u) for n,u in {**parts3d,**moving}.items()}
            worst=min(x['below_lower_edge_mm'] for x in g.values())
            stress=min(beam(u,-2)['below_lower_edge_mm'] for u in {**parts3d,**moving}.values())
            sweep.append(dict(pitch=angle,max_intersection_mm3=max(c.values()),nominal=g,min_gap_mm=worst,min_gap_minus9_mm=stress))
        row=dict(version=k,lift_mm=lift,axis_ground_mm=P['adapter_top_above_ground']+lift+H,min_gap_mm=min(i['min_gap_mm'] for i in sweep),min_if_scanner_lifted_equally_mm=min(i['min_gap_mm'] for i in sweep)+lift,scan_conflict=any(m['vertices_inside_scan_band'] for i in sweep for m in i['nominal'].values()),poses=sweep)
        print(k,lift,row['min_gap_mm'],row['scan_conflict'])
        report['configurations'].append(row)
        # Solid assembly excluding sensor, inserts and other hardware
        asm=cq.Assembly(name=k+str(lift))
        for name,x,z,clr in [('00_Slope_shoe',0,0,'gray25'),('R1_Foot',0,0,'limegreen'),('R2_Cap',0,lift-hi,'gray25'),('R'+str(lift)+'_Column',-35,lo,'gray30'),('R'+str(lift)+'_Column',35,lo,'gray30'),('A1_Fixed_head' if k=='A' else 'B1_Fork',0,lift,'limegreen')]+([('B2_Tilt_carrier',0,lift,'gray30')] if k=='B' else []):
            asm.add(parts[name],name=name+('_LH' if x<0 else '_RH' if x>0 else ''),loc=cq.Location(cq.Vector(x,0,z)),color=cq.Color(clr))
        asm.export(str(D/'assemblies'/(k+str(lift)+'.step')))
(D/'checks/results.json').write_text(json.dumps(report,indent=2))
