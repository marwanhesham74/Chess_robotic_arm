import math,hashlib,json
_seen=set()
def trajectory_id(t):return hashlib.sha256(json.dumps(t,sort_keys=True,separators=(',',':')).encode()).hexdigest()
def convert_trajectory(t,converter):
 if t.get('robot') not in (None,'robot1'):raise ValueError('hardware bridge accepts Robot1 only')
 tid=trajectory_id(t)
 if tid in _seen:raise ValueError('duplicate trajectory rejected')
 names=list(t.get('joint_names',[]));short={n.rsplit('_',1)[-1] for n in names};j1=next((i for i,n in enumerate(names) if n.endswith('_joint1') or n=='j1'),None)
 if j1 is not None and any(abs(float(p['positions'][j1]))>1e-5 for p in t.get('points',[])):raise ValueError('nonzero J1 motion rejected')
 if short not in ({'joint1','joint2','joint3'},{'joint2','joint3'},{'j1','j2','j3'},{'j2','j3'}):raise ValueError('unexpected non-planar joint rejected')
 def key(j):return next(n for n in names if n.endswith('_'+('joint2' if j=='j2' else 'joint3')) or n==j)
 out=[];prev=0.;old={'j2':90.,'j3':0.}
 for p in t.get('points',[]):
  vals={j:math.degrees(float(p['positions'][names.index(key(j))])) for j in ('j2','j3')};c=converter.target(vals['j2'],vals['j3']);tm=float(p.get('time_s',0));dt=tm-prev;out.append({'time_s':tm,'delta_time_s':dt,'conversion':c,'relative_angle_deg':{j:vals[j]-old[j] for j in ('j2','j3')},'legacy_degree_commands':[f"X{vals['j2']-old['j2']:.6f}",f"Y{vals['j3']-old['j3']:.6f}"]});old=vals;prev=tm
 _seen.add(tid)
 return {'trajectory_id':tid,'robot':'robot1','joint_names':['j2','j3'],'points':out,'synchronized_commands':[f"SEG {max(1,int(round(p['delta_time_s']*1000)))} {p['conversion']['absolute_steps']['j2']} {p['conversion']['absolute_steps']['j3']}" for p in out if p['delta_time_s']>0],'axis_order':'firmware X=J2, Y=J3','protocol_warning':'legacy firmware accepts relative degrees only; synchronized firmware uses absolute steps'}
