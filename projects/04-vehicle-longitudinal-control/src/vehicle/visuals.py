"""Plots and trajectory playback derived from exported solver rows."""
import math
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
from PIL import Image
import numpy as np
from .model import equilibrium, resistances, Parameters, actuate


COLORS = ('#087f83', '#ce6128', '#305b9d', '#6a4b80', '#415663')
CHANNELS = [
    ('v_mps', 'Speed (m/s)'), ('a_raw_mps2', 'Acceleration (m/s²)'),
    ('x_m', 'Position (m)'), ('grade_deg', 'Grade (°)'),
    ('u_actual_N', 'Traction (N)'), ('power_W', 'Wheel power (kW)'),
]


def line(ax, rows, key, label, color, style='-'):
    ax.plot([r['t_s'] for r in rows], [r[key] / (1000 if key == 'power_W' else 1) for r in rows],
            style, color=color, label=label, lw=1.8,
            drawstyle='steps-post' if key in ('grade_deg','a_raw_mps2','u_actual_N','power_W') else 'default')


def save(fig, path):
    for ext in ('png', 'svg'):
        fig.savefig(path.with_suffix('.' + ext), dpi=150)
    vector = path.with_suffix('.svg')
    vector.write_text('\n'.join(line.rstrip() for line in vector.read_text().splitlines())+'\n')
    plt.close(fig)


def plots(configs, runs, directory):
    for cfg in configs:
        name = cfg['id']
        rows = runs[name]
        fig, axes = plt.subplots(3, 2, figsize=(12, 8), layout='constrained')
        label = 'constrained' if cfg['limits_enabled'] else 'ideal benchmark'
        fig.suptitle(f"{name} · {cfg['description']} · {label} · Δt = {cfg['dt_s']} s")
        for ax, (key, ylabel) in zip(axes.flat, CHANNELS):
            line(ax, rows, key, 'Calculated', COLORS[0])
            if key == 'v_mps' and cfg['mode'] != 'open_loop':
                ax.axhline(cfg['reference_mps'], color=COLORS[1], ls='--', label='Target')
            if name in ('E02','E03') and key == 'v_mps':
                ax.axhline(equilibrium(4000, rows[-1]['grade_deg']), color=COLORS[1], ls='--', label='Speed equilibrium')
            if key == 'u_actual_N':
                for idx, (signal, desc) in enumerate([('u_cmd_N','Requested'),('F_available_N','Capacity (theoretical)' if not cfg['limits_enabled'] else 'Capacity'),
                                                      ('rolling_N','Rolling'),('drag_N','Drag'),('grade_force_N','Grade')]):
                    line(ax, rows, signal, desc, COLORS[(idx+1)%len(COLORS)], '--' if idx < 2 else ':')
            if key == 'power_W' and cfg['limits_enabled']:
                ax.axhline(cfg['parameters']['power_limit']/1000, color=COLORS[1], ls='--', label='Limit')
            for time, _ in cfg['grade_schedule'][1:]:
                ax.axvline(time, color='#58656d', ls=':', lw=1)
            ax.set(xlabel='Time (s)', ylabel=ylabel)
            ax.grid(alpha=.2)
            if len(ax.get_legend_handles_labels()[0]) > 1:
                ax.legend(fontsize=7, ncols=2)
        save(fig, directory/name/'overview')
    for names, filename, keys in [
        (('E06','E07'),'feedforward_comparison',['v_mps','error_mps','u_actual_N','grade_deg']),
        (('E08','E09'),'power_comparison',['v_mps','a_raw_mps2','u_actual_N','power_W']),
    ]:
        fig, axes = plt.subplots(2, 2, figsize=(12, 7), layout='constrained')
        fig.suptitle(f'{names[0]} / {names[1]} · Δt = 0.1 s')
        for ax, key in zip(axes.flat, keys):
            for i, name in enumerate(names):
                line(ax, runs[name], key, name, COLORS[i], '-' if i == 0 else '--')
            if names[0]=='E06':
                ax.axvline(10, color='#58656d', ls=':')
            ax.set(xlabel='Time (s)', ylabel=dict(CHANNELS).get(key,'Speed error (m/s)'))
            ax.legend()
            ax.grid(alpha=.2)
        save(fig, directory/filename)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4), layout='constrained')
    speed = np.linspace(0,60,241)
    p = Parameters()
    for request, color in zip((1000,4000,5000), COLORS):
        axes[0].plot(speed, [actuate(request,v,p,True)[1] for v in speed], label=f'{request} N request', color=color)
    axes[0].plot(speed, [actuate(0,v,p,True)[0] for v in speed], 'k--', label='Capacity')
    axes[0].axhline(p.force_limit, color='#888', lw=1, label='Force limit')
    axes[0].axvline(25, color='#888', ls=':', label='Base speed')
    axes[0].set(xlabel='Speed (m/s)', ylabel='Traction (N)')
    axes[0].legend(fontsize=8)
    speed = np.linspace(0,90,241)
    axes[1].plot(speed, [(4000-resistances(v,math.radians(5),p)[-1])/p.mass for v in speed])
    axes[1].axhline(0,color='#888',ls=':')
    axes[1].axvline(equilibrium(4000,5),color=COLORS[1],ls='--')
    axes[1].set(xlabel='Speed (m/s)', ylabel='Ideal acceleration (m/s²)')
    save(fig, directory/'operating_envelope')


def animations(configs, runs, directory):
    out = directory/'animations'
    out.mkdir(parents=True,exist_ok=True)
    for names, filename, key in [
        (('E01',),'01_hill_climb','v_mps'),
        (('E03',),'02_grade_disturbance','a_raw_mps2'),
        (('E06','E07'),'03_feedforward_comparison','error_mps'),
        (('E08','E09'),'04_power_saturation','u_actual_N'),
    ]:
        rows = runs[names[0]]
        dt = rows[1]['t_s']
        frame_ids = set(np.linspace(0,len(rows)-1,108).round().astype(int))
        events = {round(t/dt) for c in configs if c['id'] in names for t,_ in c['grade_schedule'] if t>0}
        frame_ids.update(events)
        fig = plt.figure(figsize=(12.8,7.2), dpi=100, layout='constrained')
        grid = fig.add_gridspec(2,2,width_ratios=[1.15,1])
        road = fig.add_subplot(grid[:,0])
        charts = [fig.add_subplot(grid[0,1])]
        charts.append(fig.add_subplot(grid[1,1],sharex=charts[0]))
        title = next(c['description'] for c in configs if c['id']==names[0])
        fig.suptitle(title + (' · '+ ' vs '.join(names) if len(names)>1 else ' · '+names[0]),fontsize=20)
        secondary = 'a_raw_mps2' if filename=='01_hill_climb' else 'v_mps'
        cursors = []
        for chart, signal in zip(charts, (key,secondary)):
            for i,name in enumerate(names):
                line(chart,runs[name],signal,name,COLORS[i],'-' if not i else '--')
            for time, _ in next(c for c in configs if c['id']==names[0])['grade_schedule'][1:]:
                chart.axvline(time, color='#777', ls=':', label='Grade change')
            chart.set(ylabel=dict(CHANNELS).get(signal,'Speed error (m/s)'))
            chart.legend(loc='upper center', bbox_to_anchor=(.5,1.18), ncols=3, fontsize=8)
            chart.grid(alpha=.2)
            cursors.append(chart.axvline(0,color='#172b38'))
        charts[1].set_xlabel('Simulation time (s)')
        distance = max(runs[n][-1]['x_m']-runs[n][0]['x_m'] for n in names)
        scale = max(r['u_actual_N']+r['resistance_N'] for n in names for r in runs[n])

        def update(index):
            road.clear()
            road.set(xlim=(0,100),ylim=(0,100))
            road.axis('off')
            event_label = ' · Grade changes 5° to 10°' if index in events else ''
            road.text(0,96,f"Time {rows[index]['t_s']:.1f} s{event_label}",fontsize=15,weight='bold')
            for j,n in enumerate(names):
                r=runs[n][index]
                base=67-43*j
                x=12+73*(r['x_m']-runs[n][0]['x_m'])/distance
                slope=math.tan(r['grade_rad'])*.52
                y=base+slope*(x-50)
                road.plot([3,97],[base-47*slope,base+47*slope],color='#415663',lw=2)
                road.add_patch(Rectangle((x-4,y+1),8,3,color=COLORS[j]))
                for dx in (-2.5,2.5):
                    road.add_patch(Circle((x+dx,y+.4),.8,color='#172b38'))
                for force,color,offset in [(r['u_actual_N'],COLORS[0],6),(-r['resistance_N'],COLORS[1],9)]:
                    if force:
                        road.annotate('',(x+12*force/scale,y+offset),(x,y+offset),arrowprops=dict(arrowstyle='->',color=color,lw=2))
                names_for_readout={'E06':'Fixed FF + P','E07':'Grade-aware FF + P','E08':'Power limited','E09':'Ideal'}
                road.text(1,base-14,f"{names_for_readout.get(n,n)}  ·  {r['grade_deg']:.0f}°  ·  {r['v_mps']:.2f} m/s",fontsize=14,weight='bold')
                summary = f"Acceleration {r['a_raw_mps2']:+.3f} m/s²  ·  Request {r['u_cmd_N']:.0f} N"
                road.text(1,base-20,summary,fontsize=12)
                limit = r['saturation'] if r['limits_enabled'] else 'ideal upper limits inactive'
                road.text(1,base-25,f"Delivered {r['u_actual_N']:.0f} N  ·  {r['power_W']/1000:.1f} kW  ·  {limit}",fontsize=10)
            road.text(1, -6, 'Compressed playback · teal traction / orange resistance',fontsize=9)
            for cursor in cursors:
                cursor.set_xdata([rows[index]['t_s']]*2)

        update(0)
        fig.savefig(out/(filename+'.png'),dpi=100)
        # Freeze the chart rectangles from the preview before updating cursors.
        fig.set_layout_engine('none')
        frames = []
        palette = None
        for index in sorted(frame_ids):
            update(index)
            fig.canvas.draw()
            width, height = fig.canvas.get_width_height()
            rgba = Image.frombuffer('RGBA', (width, height), fig.canvas.buffer_rgba(), 'raw', 'RGBA', 0, 1)
            rgb = rgba.convert('RGB')
            if palette is None:
                palette = rgb.quantize(colors=192)
            frames.append(rgb.quantize(palette=palette, dither=Image.Dither.NONE))
        timing = [1300 if index in events else 90 if i%3==2 else 80
                  for i,index in enumerate(sorted(frame_ids))]
        frames[0].save(out/(filename+'.gif'), save_all=True, append_images=frames[1:], duration=timing, loop=0, disposal=1)
        plt.close(fig)
