"""Geodesy for RTK-SLAM: everything is expressed in one local ENU frame (ETRS89 ellipsoid).

GT checkpoints are UTM 32N (EPSG:25832) with DHHN2016 normal heights; RTK fixes are
ETRS89 lat/lon with ellipsoidal heights. GT heights are lifted to the ellipsoid with the
GCG2016 quasigeoid (PROJ grid de_bkg_gcg2016, fetched from the PROJ CDN on first use).
Checked on the data: at RTK-fixed outdoor checkpoints h_rtk - H_gt = 48.46..48.50 m,
i.e. N ~= 48.20..48.24 m after the 0.262 m antenna-over-base offset; GCG2016 gives
48.19..48.25 m over the two sites. The official script uses a constant 48.22 m.
"""
from __future__ import annotations

from functools import lru_cache

import numpy as np
from pyproj import Transformer, network

ECEF = "EPSG:4936"      # ETRS89 geocentric
GEOG3D = "EPSG:4937"    # ETRS89 lat/lon/ellipsoidal height
UTM32 = "EPSG:25832"    # ETRS89 / UTM 32N
NORMAL_HEIGHT = "EPSG:4258+7837"  # ETRS89 lat/lon + DHHN2016 height


@lru_cache(None)
def _tf(src, dst):
    return Transformer.from_crs(src, dst, always_xy=True)


def geoid_undulation(lat, lon, model="gcg2016"):
    """Height of the (quasi)geoid above the ellipsoid [m]; `model` may be a constant."""
    lat, lon = np.asarray(lat, float), np.asarray(lon, float)
    if not isinstance(model, str):
        return np.full(lat.shape, float(model))
    if model != "gcg2016":
        raise ValueError(model)
    network.set_network_enabled(True)
    _, _, h = _tf(NORMAL_HEIGHT, GEOG3D).transform(lon, lat, np.zeros_like(lat), errcheck=True)
    return np.asarray(h)


def utm_to_geodetic(e, n, H, geoid="gcg2016"):
    lon, lat = _tf(UTM32, "EPSG:4258").transform(np.asarray(e, float), np.asarray(n, float))
    lat, lon = np.asarray(lat), np.asarray(lon)
    return lat, lon, np.asarray(H, float) + geoid_undulation(lat, lon, geoid)


class EnuFrame:
    """Local east-north-up frame tangent to the ellipsoid at (lat0, lon0, h0)."""

    def __init__(self, lat0, lon0, h0):
        self.origin = (float(lat0), float(lon0), float(h0))
        self.o = np.array(_tf(GEOG3D, ECEF).transform(lon0, lat0, h0))
        la, lo = np.radians(lat0), np.radians(lon0)
        self.R = np.array([[-np.sin(lo), np.cos(lo), 0],
                           [-np.sin(la) * np.cos(lo), -np.sin(la) * np.sin(lo), np.cos(la)],
                           [np.cos(la) * np.cos(lo), np.cos(la) * np.sin(lo), np.sin(la)]])

    def from_geodetic(self, lat, lon, h):
        x, y, z = _tf(GEOG3D, ECEF).transform(np.asarray(lon, float), np.asarray(lat, float),
                                              np.asarray(h, float))
        return (np.stack([x, y, z], -1) - self.o) @ self.R.T

    def to_geodetic(self, enu):
        xyz = np.asarray(enu) @ self.R + self.o
        lon, lat, h = _tf(ECEF, GEOG3D).transform(xyz[..., 0], xyz[..., 1], xyz[..., 2])
        return np.asarray(lat), np.asarray(lon), np.asarray(h)
