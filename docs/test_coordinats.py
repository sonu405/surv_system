import sys, numpy as np
WP = [(0,-2.5,-4.0),(4,1.5,-1.5),(8,2.5,2.0),(12,-1.0,0.5),(16,-2.5,-4.0)]
T=[w[0] for w in WP]; X=[w[1] for w in WP]; Y=[w[2] for w in WP]
dx, dy = [], []
for line in open(sys.argv[1]):
    p = line.strip().split(',')
    if len(p) < 5: continue
    t = int(p[0]) + int(p[1]) * 1e-9
    lt = t % 16.0
    dx.append(float(p[3]) - np.interp(lt, T, X))
    dy.append(float(p[4]) - np.interp(lt, T, Y))
dx, dy = np.array(dx), np.array(dy)
e = np.hypot(dx, dy)
print(f"{len(e)} rows | mean offset ({dx.mean():+.2f}, {dy.mean():+.2f}) m | median err {np.median(e):.2f} m | max {e.max():.2f} m")