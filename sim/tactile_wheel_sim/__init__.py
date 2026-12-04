"""MuJoCo simulation of the tactile tread ball (github.com/shepai/tactile_wheel).

A soft TPU (or silicone) ball turns around a still wide-angle camera at its centre.
The skin is modelled as spring-coupled nodes, one per painted marker, so the
simulated camera sees the same marker layout as the printed ball.
"""
from .materials import MATERIALS, BallGeometry, Material, WheelConfig, get_material
from .skin import SkinModel, build_skin
from .textures import N_TEXTURES, TEXTURE_NAMES, heightmap_from_stl, texture_heightmap
from .terrains import TERRAIN_NAMES, Terrain, make_terrain

__all__ = ["MATERIALS", "BallGeometry", "Material", "WheelConfig", "get_material",
           "SkinModel", "build_skin", "N_TEXTURES", "TEXTURE_NAMES", "heightmap_from_stl",
           "texture_heightmap", "TERRAIN_NAMES", "Terrain", "make_terrain",
           "RigScene", "RoverScene", "TactileWheelSensor",
           "TactileWheelRigEnv", "TactileRoverEnv"]


def __getattr__(name):              # MuJoCo-dependent parts load lazily
    if name in ("RigScene", "RoverScene"):
        from . import scenes
        return getattr(scenes, name)
    if name == "TactileWheelSensor":
        from .sensor import TactileWheelSensor
        return TactileWheelSensor
    if name in ("TactileWheelRigEnv", "TactileRoverEnv"):
        from . import envs
        return getattr(envs, name)
    raise AttributeError(name)
