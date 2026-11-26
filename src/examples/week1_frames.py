# src/examples/week1_frames.py
"""
Hafta 1 senaryosu: 3 frame zinciri
base → shoulder → elbow
"""
from acprobotics import rotx, roty, rotz, compose, make_transform, transform_point, skew_symmetric, matrix_exp3,is_so3
import numpy as np



# base → shoulder
R_bs = rotx(90)
T_bs = make_transform(R_bs, [4, 0, 3])

# shoulder → elbow
R_se = rotx(90)
T_se = make_transform(R_se, [8, 0, 0])

# base → elbow (zincir)
T_be = T_bs @ T_se

# elbow frame'indeki bir noktayı base'e taşı
p_elbow = [7, 0, -2]
p_base  = transform_point(T_be, p_elbow)

np.set_printoptions(suppress=True, precision=4)

print("p (elbow frame):", p_elbow)
print("p (base frame): ", p_base)

# X ekseni etrafında 90° → rotx(90) ile aynı olmalı
R1 = rotx(90)
R2 = matrix_exp3([1, 0, 0], 90)

print(np.allclose(R1, R2))  # True olmalı

# Test 1: Y ekseni 45°
R1 = roty(45)
R2 = matrix_exp3([0, 1, 0], 45)
print("Y45:", np.allclose(R1, R2))   # True

# Test 2: Z ekseni 180°
R1 = rotz(180)
R2 = matrix_exp3([0, 0, 1], 180)
print("Z180:", np.allclose(R1, R2))  # True

# Test 3: Keyfi eksen — SO(3)'te mi?
R = matrix_exp3([1, 1, 1], 60)
print("SO3:", is_so3(R))             # True

# Test 4: skew_symmetric özelliği — A^T = -A
K = skew_symmetric([3, 1, 4])
print("Skew:", np.allclose(K.T, -K)) # True

R = matrix_exp3([1, 1, 0], 90)
print(R)