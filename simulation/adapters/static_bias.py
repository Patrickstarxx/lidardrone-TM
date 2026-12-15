"""Read-only analysis of the 0.196 and 0 stationary pair. Times in SITL seconds."""
from pathlib import Path
import sys
import json
import numpy as np
import pyulog

np.set_printoptions(precision=6,suppress=True)


def analyze(run):
    u=pyulog.ULog(str(next(run.glob('sitl/log/*/*.ulg'))))
    d={x.name:x.data for x in u.data_list if x.multi_id==0}
    print(run,'drops',len(u.dropouts))
    if (np.any(d['actuator_armed']['armed']) or np.any(d['vehicle_status']['arming_state']!=1)
        or np.any(d['vehicle_status']['nav_state']!=4)
        or np.isin(d['vehicle_command']['command'],[176,400]).any()
        or np.any(d['estimator_selector_status']['primary_instance']!=0)):
        raise ValueError('unexpected command, mode, state or estimator')
    print('commands',d['vehicle_command']['command'],'EKF0, disarmed, LOITER')
    # Match aid stamp to raw EV sample (half the observed 8 ms filter period).
    def arr(m,k,n):return np.stack([m[k+'[%d]'%i] for i in range(n)],1).astype(float)
    def near(x,t):
     j=np.searchsorted(x,t).clip(1,len(x)-1)
     return j-(abs(x[j-1]-t)<abs(x[j]-t))
    def mul(q,r):
     w,x,y,z=q.T; a,b,c,h=r.T
     return np.stack([w*a-x*b-y*c-z*h,w*b+x*a+y*h-z*c,w*c-x*h+y*a+z*b,w*h+x*c-y*b+z*a],-1)
    def rz(q):
     w,x,y,z=q.T
     return np.stack([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)],1)
    def norm(q):return q/np.linalg.norm(q,axis=-1,keepdims=True)
    def filt(q):
     out=[];p=q[0]
     for y in q:
      dot=np.dot(p,y);theta=np.arccos(min(abs(dot),1))
      if theta>1e-9:p=norm(np.sin(.999*theta)*p+np.sign(dot)*np.sin(.001*theta)*y)
      out.append(p)
     return np.array(out)
    def rms(x):return np.sqrt(np.mean(x*x))
    m=d['estimator_aid_src_ev_hgt'];v=d['vehicle_visual_odometry'];ts=m['timestamp_sample']*1e-6
    j=near(v['timestamp_sample']*1e-6,ts+.004)
    ok=abs(v['timestamp_sample'][j]*1e-6-ts-.004)<.002
    j=j[ok];t=ts[ok];p=arr(v,'position',3)[j];qv=norm(arr(v,'q',4)[j]);obs=-m['observation'][ok];raw=-p[:,2]
    print('matched',len(j),'first',t[0],'last',t[-1],'bias topic','estimator_ev_pos_bias' in d)
    att=d['vehicle_attitude']
    idx=near(att['timestamp_sample']*1e-6,t)
    if np.ptp(att['quat_reset_counter'][idx]):
        raise ValueError('attitude reset during EV stream')
    qa=norm(arr(att,'q',4)[idx])
    qe=mul(qa,qv*[1,-1,-1,-1])
    R=rz(filt(qe))  # proxy only, initialized from first matched pair
    acc=d['sensor_combined']
    ta=(acc['timestamp'].astype(float)+acc['accelerometer_timestamp_relative'])*1e-6
    for lo,hi in [(4,8),(8,14),(4,14)]:
        i=(t>=lo)&(t<hi)
        y=arr(acc,'accelerometer_m_s2',3)[(ta>=lo)&(ta<hi)]
        print(lo,hi,'acc n/mean/std',len(y),y.mean(0),y.std(0),'horizontal norm',np.linalg.norm(y.mean(0)[:2]))
        print('proxy row',R[i].mean(0),'pairs',sum(i),'tilt deg',np.degrees(np.arccos(R[i,2])).mean(),
              'Z projection RMSE m',rms(obs[i]+(R[i]*p[i]).sum(1)))
        for k in ['ev_pos','ev_hgt']:
            a=d['estimator_aid_src_'+k]
            at=a['timestamp_sample']*1e-6
            mask=(at>=lo)&(at<hi)
            print(k,'n/fused/rejected',sum(mask),sum(a['fused'][mask]),sum(a['innovation_rejected'][mask]))
    return {k:v for k,v in u.initial_parameters.items() if k.startswith('EKF2_')}


if __name__=='__main__':
    a,b=map(Path,sys.argv[1:])
    stock=(a/'assembled.world').read_bytes()
    tag=b'<accelerometerTurnOnBiasSigma>0.196</accelerometerTurnOnBiasSigma>'
    if (stock.count(tag)!=1 or stock.replace(tag,tag.replace(b'0.196',b'0'))!=(b/'assembled.world').read_bytes()
        or any((r/'stock.world').read_bytes()!=stock or json.loads((r/'manifest.json').read_text())['seed']!=42 for r in (a,b))
        or (a/'sitl/vision.rcS').read_bytes()!=(b/'sitl/vision.rcS').read_bytes()):
        raise ValueError('not the expected single variable pair')
    pa,pb=analyze(a),analyze(b)
    if pa!=pb or pa['EKF2_GPS_CTRL']!=0:
        raise ValueError('EKF settings mismatch')
