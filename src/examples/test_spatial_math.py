# src/tests/test_spatial_math.py
import numpy as np
import pytest
from acprobotics import rotx, roty, rotz, compose, is_so3, make_transform, invert_transform

def test_rotx_is_so3():
    assert is_so3(rotx(45))

def test_roty_is_so3():
    assert is_so3(roty(90))

def test_rotz_is_so3():
    assert is_so3(rotz(180))

def test_compose_is_so3():
    R = compose(rotx(30), roty(45), rotz(60))
    assert is_so3(R)

def test_transform_inverse():
    R = compose(rotx(30), roty(45))
    T = make_transform(R, [1, 2, 3])
    T_inv = invert_transform(T)
    assert np.allclose(T_inv @ T, np.eye(4), atol=1e-10)