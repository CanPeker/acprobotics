import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.lines import Line2D
from acprobotics import rotx, make_transform, transform_point

np.set_printoptions(suppress=True, precision=4)

# --- Transformlar ---
T_base = np.eye(4)
T_bs   = make_transform(rotx(90), [4, 0, 3])
T_se   = make_transform(rotx(90), [8, 0, 0])
T_be   = T_bs @ T_se

# --- Frame çizme fonksiyonu ---
def draw_frame(ax, T, label, scale=1.5):
    origin = T[:3, 3]
    ax.quiver(*origin, *T[:3, 0]*scale, color='r', linewidth=2)
    ax.quiver(*origin, *T[:3, 1]*scale, color='g', linewidth=2)
    ax.quiver(*origin, *T[:3, 2]*scale, color='b', linewidth=2)
    ax.text(*(origin + 0.3), label, fontsize=10, fontweight='bold')

# --- Plot ---
fig = plt.figure(figsize=(10, 8))
ax  = fig.add_subplot(111, projection='3d')

draw_frame(ax, T_base, 'Base')
draw_frame(ax, T_bs,   'Shoulder')
draw_frame(ax, T_be,   'Elbow')

# Frame orijinleri arası bağlantı çizgileri
origins = [T_base[:3, 3], T_bs[:3, 3], T_be[:3, 3]]
for i in range(len(origins) - 1):
    p1, p2 = origins[i], origins[i+1]
    ax.plot([p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]],
            'k--', linewidth=1, alpha=0.5)

# Nokta
p_elbow = [7, 0, 2]
p_base  = transform_point(T_be, p_elbow)
ax.scatter(*p_base, color='red', s=100, zorder=5)
ax.text(*p_base, '  p', fontsize=10, color='red')

# Elbow orijininden p noktasına çizgi
ax.plot([T_be[0,3], p_base[0]], [T_be[1,3], p_base[1]], [T_be[2,3], p_base[2]],
        'r--', linewidth=1, alpha=0.5)

# Eksen ayarları
ax.set_xlabel('X'); ax.set_ylabel('Y'); ax.set_zlabel('Z')
ax.set_xlim(-2, 22); ax.set_ylim(-10, 10); ax.set_zlim(-5, 10)
ax.set_title('Week 1 — Frame Zinciri')

# Legend
legend = [
    Line2D([0],[0], color='r', label='X ekseni'),
    Line2D([0],[0], color='g', label='Y ekseni'),
    Line2D([0],[0], color='b', label='Z ekseni'),
    Line2D([0],[0], color='k', linestyle='--', label='Frame zinciri'),
    Line2D([0],[0], color='r', linestyle='--', label='p vektörü'),
]
ax.legend(handles=legend)

plt.tight_layout()
plt.show()