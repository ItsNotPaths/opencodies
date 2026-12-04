"""Scripted runs through the sim's C ABI: per-step hashes and the path of each car, then the same runs on a
newer build: the same bits, or how far the cars drifted.

    python3 -I tools/behave.py record    # build Debug and ReleaseFast, keep the runs in runs/behave/
    python3 -I tools/behave.py compare   # build again, compare against the kept runs
"""
import ctypes as C, hashlib, json, math, pathlib, struct, subprocess, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
SIM = ROOT / 'sim'
OUT = ROOT / 'runs' / 'behave'
MODES = {'ReleaseFast': ['--release'], 'Debug': []}


# the runs are laid out in the games' frame (x left, y up, z forward), turned to the sim's (x left, y back, z up)
def to_z_up(vector):  # a quarter turn about x
    return [vector[0], -vector[2], vector[1]]


# position, axis rows (left, up, forward -> left, back, up), velocity, angular velocity
def state_to_z_up(values):
    left, up, forward = values[3:6], values[6:9], values[9:12]
    rows = to_z_up(left) + to_z_up([-value for value in forward]) + to_z_up(up)
    return to_z_up(values[0:3]) + rows + to_z_up(values[12:15]) + to_z_up(values[15:18])


def main():
    if len(sys.argv) == 6 and sys.argv[1] == 'run':
        return run_all(sys.argv[2], sys.argv[3], sys.argv[4], sys.argv[5] if sys.argv[5] != '-' else None)
    if len(sys.argv) != 2 or sys.argv[1] not in ('record', 'compare'):
        sys.exit(__doc__)
    OUT.mkdir(parents=True, exist_ok=True)
    for mode, flags in MODES.items():
        prefix = OUT / f'out-{mode}'
        subprocess.run(['zig', 'build', *flags, '--prefix', str(prefix)], cwd=SIM, check=True)
        base = OUT / f'base-{mode}.json'
        out, against = (base, '-') if sys.argv[1] == 'record' else (OUT / f'now-{mode}.json', str(base))
        print(mode)
        subprocess.run([sys.executable, '-I', __file__, 'run', str(prefix / 'lib' / 'libsim.so'), str(SIM / 'data'), str(out), against], check=True)


def run_all(lib_path, data_dir, out_path, base_path):
    global lib, cars, mats, MESH
    lib = C.CDLL(lib_path)
    data = data_dir
    cars = data + '/cars/'
    mats = (data + '/materials/generic.zon').encode()

    class Input(C.Structure):
        _fields_ = [('steer', C.c_float), ('throttle', C.c_float), ('brake', C.c_float), ('gear', C.c_int32), ('clutch', C.c_float), ('handbrake', C.c_bool)]
    class State(C.Structure):
        _fields_ = [('f', C.c_float * 18)]
    class WheelView(C.Structure):
        _fields_ = [('centre', C.c_float * 3), ('radius', C.c_float), ('steer', C.c_float), ('travel', C.c_float), ('spin', C.c_float), ('load', C.c_float),
                    ('slip_angle', C.c_float), ('slip_ratio', C.c_float), ('grounded', C.c_bool), ('surface', C.c_char * 4)]
    class CarView(C.Structure):
        _fields_ = [('engine_rpm', C.c_float), ('wheels', WheelView * 4)]

    P = C.c_void_p
    lib.sim_create.restype = P
    lib.sim_step.argtypes = [P, C.POINTER(Input), C.c_float]; lib.sim_step.restype = C.c_bool
    lib.sim_dt.argtypes = [P, C.POINTER(C.c_float)]; lib.sim_dt.restype = C.c_bool
    lib.sim_get_state.argtypes = [P, C.POINTER(State)]; lib.sim_get_state.restype = C.c_bool
    lib.sim_set_state.argtypes = [P, C.POINTER(State)]; lib.sim_set_state.restype = C.c_bool
    lib.view_car.argtypes = [P, C.POINTER(CarView)]; lib.view_car.restype = C.c_bool
    lib.view_gear.argtypes = [P, C.POINTER(C.c_int32)]; lib.view_gear.restype = C.c_bool
    lib.view_top_gear.argtypes = [P, C.POINTER(C.c_uint32)]; lib.view_top_gear.restype = C.c_bool
    lib.sim_hash.argtypes = [P, C.POINTER(C.c_uint64)]; lib.sim_hash.restype = C.c_bool
    lib.sim_load_mesh.argtypes = [P, P, P, C.c_uint32, C.c_char_p]; lib.sim_load_mesh.restype = C.c_bool
    for name in ('sim_load_d3_car', 'sim_load_fh_car', 'sim_load_dr1_car_on_level'):
        getattr(lib, name).argtypes = [P, C.c_char_p, C.c_char_p, C.POINTER(State)]; getattr(lib, name).restype = C.c_bool
    lib.sim_load_dr1_car.argtypes = [P, C.c_char_p, C.c_char_p, C.POINTER(State), C.c_double]; lib.sim_load_dr1_car.restype = C.c_bool
    lib.sim_fh_gearbox.argtypes = [P, C.c_uint32]; lib.sim_fh_gearbox.restype = C.c_bool
    lib.sim_track_height.argtypes = [P, C.c_float, C.c_float, C.POINTER(C.c_float)]; lib.sim_track_height.restype = C.c_bool
    lib.sim_collide_cars.argtypes = [P, C.c_uint32, C.c_float]; lib.sim_collide_cars.restype = C.c_bool

    # an out value, or the record's marker when the call has none (-1 gear, 0 hash, as the ABI once returned)
    def value_or(call, s, kind, marker):
        value = kind()
        return value.value if call(s, C.byref(value)) else marker
    lib.sim_destroy.argtypes = [P]

    def height(x, z):
        return 0.25 * math.sin(x / 7) + 0.15 * math.cos(z / 5) + (0.08 * (z - 40) if z > 40 else 0)

    def terrain():
        codes = [b'TSD*', b'GLD*', b'GRS*', b'MUD*', b'SNO*', b'CON*', b'MTS*', b'SDT*', b'ZZZ*', b'DEFA']
        tris, tags = [], []
        step = 5
        for i in range(-20, 20):
            for k in range(-20, 30):
                x0, z0, x1, z1 = i * step, k * step, (i + 1) * step, (k + 1) * step
                a, b, c, d = (x0, height(x0, z0), z0), (x0, height(x0, z1), z1), (x1, height(x1, z0), z0), (x1, height(x1, z1), z1)
                code = codes[(i * 7 + k * 3) % len(codes)]
                tris += [(a, b, c), (c, b, d)]; tags += [code, code]
        def box(cx, cz, w, h):
            lo, hi = (cx - w, height(cx, cz) - 1, cz - w), (cx + w, height(cx, cz) + h, cz + w)
            p = [tuple(hi[j] if (n >> j) & 1 else lo[j] for j in range(3)) for n in range(8)]
            for f in ((0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5), (0, 2, 3, 1), (4, 5, 7, 6)):
                tris.append((p[f[0]], p[f[1]], p[f[2]])); tris.append((p[f[0]], p[f[2]], p[f[3]])); tags.extend([b'DEFA', b'DEFA'])
        for cx, cz in ((1.5, 18), (-2, 30), (0.5, 45), (3, 60), (-1, 75)):
            box(cx, cz, 0.3, 6)
        box(0, 120, 30, 4)  # a wall
        tris = [(to_z_up(a), to_z_up(b), to_z_up(c)) for a, b, c in tris]
        corners = (C.c_float * 9 * len(tris))()
        for t, out in zip(tris, corners):
            for j, v in enumerate(t):
                for q in range(3): out[3 * j + q] = v[q]
        codes_arr = (C.c_char * 4 * len(tags))()
        for t, out in zip(tags, codes_arr): out.raw = t
        return corners, codes_arr, len(tris)

    MESH = terrain()

    # made in y-up; turned (pair) before placed
    def pose(x, z, up=0.45, turned=False):
        s = State()
        vals = [x, height(x, z) + up, z, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0]
        if turned: vals[3], vals[11] = -1, -1
        vals = state_to_z_up(vals)
        for i, v in enumerate(vals): s.f[i] = v
        return s

    def inputs(i, reverse_at=None):
        gear = 1 + min(i // 120, 4)
        if reverse_at and reverse_at[0] <= i < reverse_at[1]: gear = 10
        return Input(steer=0.35 * math.sin(i / 23), throttle=0.0 if i % 90 > 80 else 1.0, brake=0.6 if i % 150 > 140 else 0.0,
                     gear=gear, clutch=1.0 if i % 120 < 6 else 0.0, handbrake=(i % 200) in range(190, 196))

    TRACK = []  # per run: pos, vel, forward every step

    def record(s, h, with_hash):
        st, cv = State(), CarView()
        assert lib.sim_get_state(s, C.byref(st)) and lib.view_car(s, C.byref(cv))
        h.update(struct.pack('<18f', *st.f))
        TRACK.append(list(st.f[0:3]) + list(st.f[12:15]) + [-value for value in st.f[6:9]])  # forward: -axes[1]
        h.update(struct.pack('<f', cv.engine_rpm))
        for w in cv.wheels:
            h.update(struct.pack('<10f', *w.centre, w.radius, w.steer, w.travel, w.spin, w.load, w.slip_angle, w.slip_ratio))
            h.update(bytes([w.grounded]) + w.surface)
        h.update(struct.pack('<ii', value_or(lib.view_gear, s, C.c_int32, -1), value_or(lib.view_top_gear, s, C.c_uint32, -1)))
        if with_hash: h.update(struct.pack('<Q', value_or(lib.sim_hash, s, C.c_uint64, 0)))

    def run(make, steps, reverse_at=None, with_hash=True):
        s = make()
        dt = C.c_float(); assert lib.sim_dt(s, C.byref(dt))
        marks, h = [], hashlib.sha256()
        for i in range(steps):
            assert lib.sim_step(s, C.byref(inputs(i, reverse_at)), dt)
            record(s, h, with_hash)
            if i % 50 == 49: marks.append(h.hexdigest()[:16])
        lib.sim_destroy(s)
        return marks

    def with_mesh(s):
        assert lib.sim_load_mesh(s, MESH[0], MESH[1], MESH[2], mats)
        return s

    def d3_flat():
        return lib.sim_create()

    def d3_mesh():
        s = with_mesh(lib.sim_create()); p = pose(0, 0); assert lib.sim_set_state(s, C.byref(p)); return s

    def d3_file(name):
        def make():
            s = with_mesh(lib.sim_create()); p = pose(0, 0)
            assert lib.sim_load_d3_car(s, (cars + name).encode(), mats, C.byref(p)); return s
        return make

    def dr1(name, on_level):
        def make():
            s = with_mesh(lib.sim_create()); p = pose(0, 0, 0.5)
            if on_level: assert lib.sim_load_dr1_car_on_level(s, (cars + name).encode(), mats, C.byref(p))
            else: assert lib.sim_load_dr1_car(s, (cars + name).encode(), mats, C.byref(p), C.c_double(120.0))
            return s
        return make

    def fh(name, mode):
        def make():
            s = with_mesh(lib.sim_create()); p = pose(0, 0, 0.4)
            assert lib.sim_load_fh_car(s, (cars + name).encode(), mats, C.byref(p)); assert lib.sim_fh_gearbox(s, mode); return s
        return make

    def pair():
        a, b = with_mesh(lib.sim_create()), with_mesh(lib.sim_create())
        pa, pb = pose(0, 0), pose(0.6, 25, turned=True)
        assert lib.sim_set_state(a, C.byref(pa)) and lib.sim_set_state(b, C.byref(pb))
        arr = (C.c_void_p * 2)(a, b)
        h, marks = hashlib.sha256(), []
        for i in range(400):
            for s in (a, b): assert lib.sim_step(s, C.byref(inputs(i)), C.c_float(0.04))
            assert lib.sim_collide_cars(arr, 2, C.c_float(0.04))
            for s in (a, b): record(s, h, True)
            if i % 50 == 49: marks.append(h.hexdigest()[:16])
        return marks

    runs = {
        'd3_flat': lambda: run(d3_flat, 750, (500, 560)),
        'd3_mesh': lambda: run(d3_mesh, 750, (500, 560)),
        'd3_hatch_file': lambda: run(d3_file('hatch.zon'), 750, (300, 340)),
        'dr1_coupe_level': lambda: run(dr1('coupe.zon', True), 1500, (900, 1000), False),
        'dr1_coupe_sea': lambda: run(dr1('coupe.zon', False), 900, None, False),
        'fh_roadster_auto': lambda: run(fh('roadster.zon', 0), 1200, (900, 960), False),
        'fh_wagon_manual': lambda: run(fh('wagon.zon', 1), 1200, None, False),
        'fh_roadster_pedal': lambda: run(fh('roadster.zon', 2), 900, None, False),
        'pair': pair,
    }
    out, tracks = {}, {}
    for k, f in runs.items():
        TRACK.clear(); out[k] = f(); tracks[k] = list(TRACK)
    json.dump({'marks': out, 'tracks': tracks}, open(out_path, 'w'))

    def angle(u, v):
        cross = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        return math.atan2(math.sqrt(sum(c * c for c in cross)), sum(p * q for p, q in zip(u, v)))

    def drift(a, b):
        dist = lambda x, y: math.sqrt(sum((p - q) ** 2 for p, q in zip(x, y)))
        pos = [dist(x[0:3], y[0:3]) for x, y in zip(a, b)]
        vel = [dist(x[3:6], y[3:6]) for x, y in zip(a, b)]
        yaw = [math.degrees(angle(x[6:9], y[6:9])) for x, y in zip(a, b)]
        first = next((i for i, d in enumerate(pos) if d > 0.01), None)
        return f'max pos {max(pos):.2e} m, vel {max(vel):.2e} m/s, heading {max(yaw):.2e} deg; first >1 cm at sample {first}'
    if base_path:
        base = json.load(open(base_path))
        bad = 0
        for k in base['marks']:
            first = next((i for i, (x, y) in enumerate(zip(base['marks'][k], out[k])) if x != y), None)
            if first is not None or len(base['marks'][k]) != len(out[k]):
                bad += 1; print(f'DIFF {k}: bits from step ~{(first or 0) * 50}; ' + drift(base['tracks'][k], tracks[k]))
        print('same bits' if bad == 0 else f'{bad} runs differ in bits')
    else:
        print('recorded', {k: len(v) for k, v in out.items()})


if __name__ == '__main__':
    main()
