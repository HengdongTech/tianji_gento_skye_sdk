"""Draw the three time histories from compare_live.py."""
from pathlib import Path
import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np

home = Path(__file__).resolve().parent
z = np.genfromtxt(home/'curves.csv', delimiter=',', names=True)
t = z['t_s']
regular = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',size=11)
bold = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',size=13)
ink = '#153046'
blue,orange,green = '#3056AC','#CA5517','#058377'
mpl.rcParams.update({'axes.spines.top':False,'axes.spines.right':False, 'axes.spines.left':False,
                     'axes.edgecolor':'#CBD4DD','text.color':ink, 'ytick.color':ink,'xtick.color':ink})
fig,axs = plt.subplots(3,1,figsize=(12,8.5),sharex=True)
fig.subplots_adjust(left=.08, right=.96, top=.84, bottom=.11, hspace=.54)
fig.text(.04,.934,'000071   |   真机回放的时间差',fontproperties=bold,fontsize=21)
fig.text(.04,.89,'同一条 MoveFlipOneNewHome 录制  ·  原方案五两次真机记录  ·  方案五＋570 mm 在线一倍速',fontproperties=regular)
for ax, (key, title, ymax) in zip(axs,[('ref_fb','原录制与关节反馈的 TCP 位置差  (mm)',320),
                                      ('cmd_fb','下发指令与关节反馈的 TCP 位置差  (mm)',105),
                                      ('gap','在线版输入进度领先下发进度的时间  (ms)',680)]):
    ax.set_title(title,loc='left',pad=10,fontproperties=bold)
    ax.grid(axis='y',color='#DDE5EC',lw=.7)
    ax.set_xlim(0,15.6)
    ax.set_ylim(0,ymax)
    ax.tick_params(length=0,pad=7)
    if key=='gap':
        ax.fill_between(t,z['progress_gap_ms'],color='#FCE9DA')
        ax.plot(t,z['progress_gap_ms'],color=orange,lw=1.9)
        i=z['progress_gap_ms'].argmax()
        ax.annotate('峰值约 581 ms',(t[i],z['progress_gap_ms'][i]),(8.5,556),
                    fontproperties=regular,color=orange,arrowprops={'arrowstyle':'->','color':orange})
        ax.set_xlabel('距正式段开始的时间  (s)',fontproperties=regular)
    else:
        for label,col,group in [('方案五 A',blue,'V51'),('方案五 B',green,'V52'),('在线版',orange,'new')]:
            ax.plot(t,z[group+'_'+key],label=label,color=col,lw=1.55 if group=='new' else 1.2)
        if key=='ref_fb':
            ax.legend(ncol=3,frameon=False,prop=regular,loc='lower right',bbox_to_anchor=(1.,1.0),borderaxespad=0)
fig.text(.04,.014,'上两图按相同时刻比较，取每个时刻左右手较大值。下图按录制时间轴计算，不含实体伺服延迟。',fontproperties=regular,color='#496171')
fig.savefig(home/'timing.png',dpi=140,facecolor='white')
