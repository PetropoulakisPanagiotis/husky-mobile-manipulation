"""Generate the HSKY OS0 visual in metres from independent radial profiles."""
import math
from pathlib import Path
import struct

# All design dimensions below are in millimetres. Four samples per rib.
N = 144
PLATE = 22.5
BODY = 58.35
HEIGHT = 74.2
RADIUS = 43.5


def profile(z, radius, *, square=False, port=False, ribs=False):
    for i in range(N):
        a = i * math.tau / N
        x, y = math.cos(a), math.sin(a)
        r = radius
        if square:
            # Square mounting flange with chamfered corners.
            r = min(radius / max(abs(x), abs(y)), (2 * radius - 7) / (abs(x) + abs(y)))
        if port and y > 0 and abs(x) < 0.21:
            r = 53 / y  # Xacro rotates the local +Y connector toward -X.
        if ribs and i % 4 in (1, 2):
            r -= 6
        yield (r * x / 1000, r * y / 1000, z / 1000)


def housing():
    rings = [profile(0, 53, square=True), profile(2, 55, square=True),
             profile(9, 55, square=True), profile(11, 53, square=True),
             profile(13, 46), profile(14, 46, ribs=True),
             profile(20, 46, ribs=True), profile(21, 44), profile(PLATE, 42)]
    # Lower collar, connector, recessed optical band and finned cap.
    for z, radius in [(0.8, RADIUS), (3, RADIUS), (4, 42), (6, 42),
                      (17, 42), (19, 42), (20, RADIUS), (22, RADIUS),
                      (23, 40), (51, 40), (52, RADIUS), (55, RADIUS),
                      (56, 42), (BODY, 42), (60, RADIUS), (61, RADIUS),
                      (73, RADIUS), (HEIGHT, 42)]:
        rings.append(profile(PLATE + z, radius, port=z in (6, 17), ribs=z >= 61))
    return [list(ring) for ring in rings]


def triangles(rings):
    for j in range(N):
        k = (j + 1) % N
        yield (0, 0, 0), rings[0][k], rings[0][j]
        for lo, hi in zip(rings, rings[1:]):
            yield lo[j], lo[k], hi[k]
            yield lo[j], hi[k], hi[j]
        yield (0, 0, rings[-1][0][2]), rings[-1][j], rings[-1][k]


def write_stl(path):
    rings = housing()
    with path.open('wb') as out:
        out.write(struct.pack('<80sI', b'HSKY parametric OS0 visual, metres', 2 * N * len(rings)))
        for a, b, c in triangles(rings):
            x, y, z = (v - u for u, v in zip(a, b))
            i, j, k = (v - u for u, v in zip(a, c))
            normal = (y*k - z*j, z*i - x*k, x*j - y*i)
            length = math.hypot(*normal)
            out.write(struct.pack('<12fH', *(v / length for v in normal), *a, *b, *c, 0))


if __name__ == '__main__':
    write_stl(Path(__file__).with_name('ouster_os0.stl'))
