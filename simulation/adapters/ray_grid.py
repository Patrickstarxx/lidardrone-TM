"""Reproject Classic block_laser ranges onto the actual 1:1 SDF ray grid."""
from xml.etree import ElementTree as ET

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud


def grid(path):
    scan=ET.parse(path).find("world/model[@name='iris']/link[@name='base_link']/sensor[@type='ray']/ray/scan")
    axes=[]
    for key in ('horizontal','vertical'):
        axis=scan.find(key)
        if float(axis.findtext('resolution'))!=1:
            raise ValueError('requires one sample per ray')
        a,b=(float(axis.findtext(k+'_angle')) for k in ('min','max'))
        axes.append(np.linspace(a,b,int(axis.findtext('samples'))))
    az,el=np.meshgrid(*axes)
    def unit(a,e):
        return np.stack((np.cos(e)*np.cos(a),np.cos(e)*np.sin(a),np.sin(e)),axis=-1).reshape(-1,3)
    # In this Classic plugin, range[i,j] is assigned the midpoint angle
    # between (i,j) and its upper neighbour, clamped at the last row/column.
    return unit(az,el),unit((az+az[:,np.r_[1:az.shape[1],-1]])/2,
                             (el+el[np.r_[1:el.shape[0],-1],:])/2)


if __name__=='__main__':
    directions,expected=grid('assembled.world')
    rospy.init_node('ray_grid')
    pub=rospy.Publisher('/delivery_sim/sensors/ray_grid',PointCloud,queue_size=3)
    def receive(msg):
        if msg.header.frame_id!='lidar_link' or len(msg.points)!=len(expected):
            rospy.logerr_throttle(2,'unexpected ray grid or frame')
            return
        xyz=np.array([(p.x,p.y,p.z) for p in msg.points])
        ranges=np.linalg.norm(xyz,axis=1)[:,None]
        if not (np.isfinite(ranges).all() and ranges.min()>0 and
                np.max(abs(xyz/ranges-expected))<1e-5):
            rospy.logerr_throttle(2,'unexpected block_laser projection')
            return
        for p,v in zip(msg.points,(directions*ranges).tolist()):
            p.x,p.y,p.z=v
        pub.publish(msg)
    sub=rospy.Subscriber('/delivery_sim/sensors/raw/cloud',PointCloud,receive,queue_size=3,buff_size=1048576)
    rospy.spin()
