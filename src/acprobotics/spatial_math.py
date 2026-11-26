# src/acprobotics/spatial_math.py
"""
Robotik için temel uzay geometrisi fonksiyonları.
Modern Robotics (Lynch & Park) notasyonuna uygun.
"""

import numpy as np


# ─── Rotasyon Matrisleri ──────────────────────────────────────────────────────

def rotx(theta_deg: float) -> np.ndarray:
    """X ekseni etrafında rotasyon matrisi. SO(3) ∈ R^(3x3)"""
    t = np.radians(theta_deg)
    return np.array([
        [1,          0,           0],
        [0,  np.cos(t), -np.sin(t)],
        [0,  np.sin(t),  np.cos(t)]
    ])

def roty(theta_deg: float) -> np.ndarray:
    """Y ekseni etrafında rotasyon matrisi."""
    t = np.radians(theta_deg)
    return np.array([
        [ np.cos(t), 0, np.sin(t)],
        [         0, 1,         0],
        [-np.sin(t), 0, np.cos(t)]
    ])

def rotz(theta_deg: float) -> np.ndarray:
    """Z ekseni etrafında rotasyon matrisi."""
    t = np.radians(theta_deg)
    return np.array([
        [np.cos(t), -np.sin(t), 0],
        [np.sin(t),  np.cos(t), 0],
        [        0,          0, 1]
    ])

def compose(*rotations: np.ndarray) -> np.ndarray:
    """
    Rotasyon matrislerini zincirler: R1 @ R2 @ ... @ Rn
    Sıra: soldan sağa (space frame / extrinsic).
    """
    result = np.eye(3)
    for R in rotations:
        result = result @ R
    return result


# ─── SO(3) Doğrulama ─────────────────────────────────────────────────────────

def is_so3(R: np.ndarray, tol: float = 1e-6) -> bool:
    """R'nin geçerli bir rotasyon matrisi olup olmadığını kontrol eder."""
    if R.shape != (3, 3):
        return False
    orthogonal = np.allclose(R.T @ R, np.eye(3), atol=tol)
    det_one    = np.isclose(np.linalg.det(R), 1.0, atol=tol)
    return orthogonal and det_one


# ─── Homojen Dönüşümler ───────────────────────────────────────────────────────

def make_transform(R: np.ndarray, p: np.ndarray) -> np.ndarray:
    """4x4 homojen dönüşüm matrisi T = [R p; 0 1]"""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3,  3] = np.asarray(p).flatten()
    return T

def invert_transform(T: np.ndarray) -> np.ndarray:
    """T^(-1) = [R.T  -R.T @ p; 0  1]"""
    R = T[:3, :3]
    p = T[:3,  3]
    return make_transform(R.T, -R.T @ p)

def transform_point(T: np.ndarray, point: np.ndarray) -> np.ndarray:
    """3D noktayı T ile dönüştürür. point: (3,) → sonuç: (3,)"""
    p = np.asarray(point).flatten()
    return (T @ np.append(p, 1.0))[:3]


def skew_symmetric(omega: np.ndarray) -> np.ndarray:
    w = np.asarray(omega).flatten()
    return np.array([
        [    0, -w[2],  w[1]],
        [ w[2],     0, -w[0]],
        [-w[1],  w[0],     0]
    ])

def matrix_exp3(omega: np.ndarray, theta_deg: float) -> np.ndarray:
    w = np.asarray(omega).flatten()
    w_hat = w / np.linalg.norm(w)          # normalize et → birim eksen
    theta = np.radians(theta_deg)
    
    K = skew_symmetric(w_hat)              # [ω̂]
    
    return (np.eye(3)
            + np.sin(theta) * K
            + (1 - np.cos(theta)) * K @ K)