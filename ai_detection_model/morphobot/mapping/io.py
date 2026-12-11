"""Save / load a VoxelMap so maps can be re-processed and re-planned offline."""

from __future__ import annotations

import numpy as np

from morphobot.mapping.voxel_map import VoxelMap


def load_voxel_map(path, mcfg) -> VoxelMap:
    d = np.load(path)
    vm = VoxelMap(mcfg)
    if tuple(d["shape"]) != vm.shape:
        raise ValueError(f"map shape {tuple(d['shape'])} != config shape {vm.shape}")
    vm.L[:] = d["L"]
    vm.zsum[:] = d["zsum"]
    vm.zcnt[:] = d["zcnt"]
    vm.up_cnt[:] = d["up"]
    return vm
