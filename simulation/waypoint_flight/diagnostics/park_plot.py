#!/usr/bin/env python3
"""Make read-only mission plots from the exported ENU trajectory and controller events."""
from argparse import ArgumentParser
from pathlib import Path
import json
import numpy as np

from baro_plot import plt, font, base, save, INK, MUTED, GRID, TRUE, LOCAL, LIO

TARGET = '#5b6571'


def main(d, title, out):
    meta = json.loads((d/'height.json').read_text())
    data = np.genfromtxt(d/'height-trace.csv', names=True, delimiter=',')
    legs = meta['legs']
    points = np.asarray([leg['goal'] for leg in legs])
    body = np.asarray([leg['gz'] for leg in legs])
    local = np.asarray([leg['local'] for leg in legs])
    if len(points) != 7:
        raise ValueError('This figure compares seven recorded arrivals.')
    marks = np.arange(1,8)
    fig = plt.figure(figsize=(12,7.1))
    fig.subplots_adjust(left=.078,right=.96,top=.807,bottom=.168,wspace=.256)
    fig.text(.065,.924,title,fontproperties=font(19),color=INK)
    a,b = fig.subplots(1,2,gridspec_kw={'width_ratios':[1,1.13]})
    base(a,'水平轨迹与原控制器切点','北向 Y（米）')
    a.set_xlabel('东向 X（米）',fontproperties=font(10),color=MUTED,labelpad=7)
    a.set_aspect('equal',adjustable='datalim')
    a.grid(axis='x',color=GRID,lw=.7)
    route = np.vstack(([0,0], points[:,:2]))
    a.plot(route[:,0],route[:,1],color=TARGET,ls=':',marker='x',lw=1.35,label='原航点及连线')
    a.plot(data['local_x'],data['local_y'],ls='--',color=LOCAL,lw=1.15,label='MAVROS 本地位置')
    a.plot(data['gz_x'],data['gz_y'],color=TRUE,lw=1.55,label='Gazebo 真值')
    a.scatter(body[:,0],body[:,1],s=34,color=TRUE,zorder=5)
    a.scatter(local[:,0],local[:,1],s=29,color=LOCAL,zorder=4,marker='D')
    offsets = [(-19,-17),(8,-17),(11,-4),(11,-6),(8,10),(-17,11),(-24,4)]
    for i,p,off in zip(marks,body,offsets):
        a.annotate('P%d'%i,p[:2],xytext=off,textcoords='offset points',
                   color=INK,fontsize=10,annotation_clip=False)
    a.margins(x=.18,y=.13)
    base(b,'收到 wypt_reached 时的高度','高度 Z（米）')
    b.set_xlabel('原航点序号',fontproperties=font(10),color=MUTED,labelpad=9)
    b.set_xlim(.6,7.4)
    b.set_xticks(marks)
    b.set_ylim(0,max(body[:,2].max(),local[:,2].max(),points[:,2].max())*1.2)
    b.axvspan(4.73,5.27,color='#e8f1f2',zorder=0)
    b.plot(marks,points[:,2],color=TARGET,ls=':',marker='x',lw=1.5,ms=7)
    b.plot(marks,local[:,2],color=LOCAL,ls='--',marker='D',lw=1.3,ms=5)
    b.plot(marks,body[:,2],color=TRUE,marker='o',lw=1.75,ms=6)
    b.text(5,.94,'P5',transform=b.get_xaxis_transform(),ha='center',color=INK,fontsize=10)
    fig.legend(*a.get_legend_handles_labels(),loc='upper left',bbox_to_anchor=(.055,.923),
               ncol=3,frameon=False,prop=font(10),handlelength=2.8)
    fig.text(.065,.043,'P5    目标 %.3f m     本地 %.3f m     真值 %.3f m     真值 − 本地 %+.3f m' %
             (points[4,2],local[4,2],body[4,2],body[4,2]-local[4,2]),color=INK,fontproperties=font(11.5))
    save(fig, out)


if __name__ == '__main__':
    p = ArgumentParser(description=__doc__)
    p.add_argument('table_dir',type=Path)
    p.add_argument('title')
    p.add_argument('out',type=Path)
    args = p.parse_args()
    main(args.table_dir,args.title,args.out)
