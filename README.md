# acprobotics

Robotics math library built while following **Modern Robotics** (Lynch & Park).

## Contents

### `spatial_math.py`
Pure Python/NumPy functions for 3D spatial geometry:

| Function | Description |
|----------|-------------|
| `rotx(theta)` | Rotation matrix about X axis |
| `roty(theta)` | Rotation matrix about Y axis |
| `rotz(theta)` | Rotation matrix about Z axis |
| `compose(*rotations)` | Chain multiply rotation matrices |
| `is_so3(R)` | Validate rotation matrix |
| `make_transform(R, p)` | Build 4×4 homogeneous transform |
| `invert_transform(T)` | Efficient T inverse |
| `transform_point(T, p)` | Apply transform to a point |
| `skew_symmetric(omega)` | 3×3 skew-symmetric [ω] matrix |
| `matrix_exp3(omega, theta)` | Rodrigues formula → R |

## Usage

```python
from acprobotics import rotx, make_transform, transform_point

T = make_transform(rotx(90), [4, 0, 3])
p = transform_point(T, [1, 0, 0])
```

## Setup

```bash
export PYTHONPATH="/path/to/acpRobotic/src:$PYTHONPATH"
```

## Roadmap
- [x] Week 1 — SO(3), homogeneous transforms, Rodrigues
- [ ] Week 2 — Forward kinematics, Jacobian
- [ ] Week 3 — Inverse kinematics