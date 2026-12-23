"""TruckSim 2019 external road ABI and native wheel centre tracking."""

import ctypes
import numpy as np

WHEELS = ("L1", "R1", "L2", "R2")
DOUBLE_PTR = ctypes.POINTER(ctypes.c_double)
ROAD_CALLBACK = ctypes.CFUNCTYPE(
    None,
    ctypes.c_double,
    ctypes.c_double,
    ctypes.c_int,
    DOUBLE_PTR,
    DOUBLE_PTR,
    DOUBLE_PTR,
    DOUBLE_PTR,
    DOUBLE_PTR,
)


class STIRoad:
    def __init__(self, exports, scene, solver_dll, wrapper_dll, mode):
        self.mode = mode
        self.scene = dict(scene)
        self.solver_dll = solver_dll
        self.wrapper_dll = wrapper_dll
        self.index = {n: i for i, n in enumerate(exports)}
        if any(a + "_" + w not in self.index for a in ("X", "Y") for w in WHEELS):
            raise ValueError("four hub XY exports required")
        self.points = None
        self.planes = None
        self.time = 0.0
        self.installed = False
        self.original = None
        self.query_count = 0
        self.unsupported_queries = 0
        self.error = None
        self.rows = []
        self.last_sample = {}
        self.wheel_by_instance = {}

    def update(self, t, exports):
        self.time = float(t)
        p = np.array(
            [
                [exports[self.index["X_" + w]], exports[self.index["Y_" + w]]]
                for w in WHEELS
            ],
            float,
        )
        if not np.isfinite(p).all():
            raise ValueError("nonfinite native hub position")
        self.points = p

    def install(self):
        if self.installed:
            return
        if self.solver_dll is None or self.wrapper_dll is None:
            raise ValueError("native callback libraries required")
        self.solver = ctypes.CDLL(str(self.solver_dll))
        self.wrapper = ctypes.CDLL(str(self.wrapper_dll))
        # vs_api.h: y,x,inst,z,dzdy,dzdx,mu. Do not pass the eight-argument
        # external callback signature to this seven-argument native function.
        self.original = self.solver.vs_get_road_contact
        self.original.argtypes = [
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_int,
            DOUBLE_PTR,
            DOUBLE_PTR,
            DOUBLE_PTR,
            DOUBLE_PTR,
        ]
        self.original.restype = None
        self.callback = ROAD_CALLBACK(self.query)  # retained until process exit
        setter = self.wrapper.vs_sti_get_road_contact_ext
        setter.argtypes = [ROAD_CALLBACK]
        setter.restype = None
        setter(self.callback)
        self.installed = True
