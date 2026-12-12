"""Measure active simulation processes inside our private PID namespace."""
import csv
import os
from pathlib import Path
import time
import rospy

rospy.init_node('shadow_resources')
hz=os.sysconf('SC_CLK_TCK')
names={'gzserver','px4','fastlio_mapping','record','ego_planner_nod','mavros_node','python3','python3.8'}
with open('resources.csv','w',buffering=1) as log:
    out=csv.writer(log)
    out.writerow(['wall_s','sim_s','available_mb','pid','name','cpu_s','rss_mb'])
    while not rospy.is_shutdown():
        wall,sim=time.monotonic(),rospy.get_time()
        avail=int(Path('/proc/meminfo').read_text().split('MemAvailable:')[1].split()[0])/1024
        for file in Path('/proc').glob('[0-9]*/stat'):
            try:
                row=file.read_text().split()
                if row[1][1:-1] in names:
                    out.writerow([wall,sim,avail,row[0],row[1][1:-1],(int(row[13])+int(row[14]))/hz,
                                  int(row[23])*os.sysconf('SC_PAGE_SIZE')/1048576])
            except (OSError,ValueError,IndexError):
                continue
        time.sleep(.5)
