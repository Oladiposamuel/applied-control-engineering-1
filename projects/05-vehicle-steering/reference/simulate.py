"""Run with Python 3, numpy and matplotlib. Output is relative to this file."""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

out = Path(__file__).resolve().parents[1] / 'figures'
L, speed, dt = 2.7, 5., .02
time = np.arange(601) * dt
x_path = np.arange(0, 80.01, .05)
u = np.clip((x_path - 10) / 30, 0, 1)
path = np.column_stack((x_path, 3.5 * u**3 * (10 - 15*u + 6*u**2)))

def track(lookahead):
    position = np.zeros(2)
    heading = 0.
    rows = []
    closest = 0
    for t in time:
        # Search the forward path for the first circle intersection.
        distances = np.linalg.norm(path - position, axis=1)
        closest += np.argmin(distances[closest:])
        outside = np.flatnonzero(distances[closest:] >= lookahead)
        end = closest + outside[0] if len(outside) else len(path)-1
        start = max(closest, end-1)
        lo, hi = path[start].copy(), path[end].copy()
        if distances[start] < lookahead <= distances[end]:
            for _ in range(24):
                mid = (lo + hi)/2
                if np.linalg.norm(mid-position) < lookahead:
                    lo = mid
                else:
                    hi = mid
        target = hi-position
        lateral = -np.sin(heading)*target[0] + np.cos(heading)*target[1]
        steering = np.arctan2(2*L*lateral, target @ target)
        a,b = path[max(0,closest-1)],path[min(len(path)-1,closest+1)]
        tangent = np.arctan2(*(b-a)[::-1])
        normal = np.array([-np.sin(tangent), np.cos(tangent)])
        e = (position-path[closest]) @ normal
        he = np.arctan2(np.sin(heading-tangent),np.cos(heading-tangent))
        rows.append([t,*position,heading,steering,e,he])
        position += dt*speed*np.array([np.cos(heading),np.sin(heading)])
        heading += dt*speed*np.tan(steering)/L
    return np.array(rows)

fig, axes = plt.subplots(4,1,figsize=(9,10),layout='constrained')
axes[0].plot(*path.T,'k--',label='Assigned path')
for distance in (3,5,8):
    r = track(distance)
    label = f'{distance} m lookahead'
    axes[0].plot(r[:,1],r[:,2],label=label)
    for ax,col,scale in zip(axes[1:],(4,5,6),(180/np.pi,1,180/np.pi)):
        ax.plot(time,r[:,col]*scale,label=label)
    if distance == 5:
        np.savetxt(out.parent/'reference/lane-change.csv',r,delimiter=',',header='t_s,x_m,y_m,heading_rad,steering_rad,cross_track_m,heading_error_rad',comments='')
for ax,title,unit in zip(axes,['Rear-axle trajectory (lateral axis enlarged)','Steering command','Signed cross-track error','Heading error'],['Y (m)','Degrees','Metres','Degrees']):
    ax.set(title=title,ylabel=unit,xlabel='X (m)' if ax is axes[0] else 'Time (s)')
    ax.grid(alpha=.2)
axes[0].set_xlim(0,60)
axes[0].legend(ncol=2)
fig.savefig(out/'tracking-results.png',dpi=150)
radius=L/np.tan(np.deg2rad(10))
t=np.arange(11)*.1
psi=speed*t/radius
exact=np.array([radius*np.sin(psi),radius*(1-np.cos(psi))])
euler=np.c_[np.zeros(2),np.cumsum(.1*speed*np.array([np.cos(psi[:-1]),np.sin(psi[:-1])]),axis=1)]
fig,ax=plt.subplots(figsize=(8,3.2),layout='constrained')
ax.plot(*exact,label='Analytical arc')
ax.plot(*euler,'o--',ms=3,label='Forward Euler, 0.1 s')
ax.set(aspect='equal',xlabel='X (m)',ylabel='Y (m)',title='First second of a constant +10° left turn')
ax.legend()
ax.grid(alpha=.25)
fig.savefig(out/'constant-turn.png',dpi=150)
print('Exact endpoint',exact[:,-1],'Euler',euler[:,-1])
