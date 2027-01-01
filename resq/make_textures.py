"""Small procedural textures for resq_city.wbt (needs numpy + matplotlib; PNGs are committed)."""
import numpy as np
from matplotlib.image import imsave

N, rng = 256, np.random.default_rng(7)


def noise(scale):
    a = rng.random((N // scale, N // scale))
    return np.kron(a, np.ones((scale, scale)))


def grain(rgb, amp):
    g = (noise(1) - .5) * amp + (noise(8) - .5) * amp + (noise(32) - .5) * amp
    return np.clip(np.array(rgb)[None, None, :] + g[..., None], 0, 1)


def cracks(img, n, shade=0.45):
    for _ in range(n):
        x, y = rng.integers(0, N, 2)
        for _ in range(int(rng.integers(30, 140))):
            x, y = (x + rng.integers(-1, 2)) % N, (y + 1) % N
            img[y, x] *= shade
    return img


def main(out="worlds/textures"):
    plaster = cracks(grain((.78, .73, .64), .10), 7)
    concrete = cracks(grain((.55, .54, .52), .18), 5)
    asphalt = grain((.17, .18, .19), .14)
    wood = grain((.52, .36, .22), .07)
    for i in range(0, N, 32):
        wood[i:i + 2] *= .55
        k = int(rng.integers(0, N))
        wood[i:i + 32, k:k + 2] *= .6
    tile = grain((.66, .68, .68), .08)
    tile[::64] *= .6
    tile[1::64] *= .6
    tile[:, ::64] *= .6
    tile[:, 1::64] *= .6
    brick = grain((.55, .27, .20), .14)
    for row, i in enumerate(range(0, N, 32)):
        brick[i:i + 3] = (.6, .57, .52)
        for j in range((row % 2) * 32, N, 64):
            brick[i:i + 32, j:j + 3] = (.6, .57, .52)
    facade = grain((.62, .58, .52), .08)
    for y in range(24, N, 64):
        for x in range(16, N, 64):
            facade[y:y + 36, x:x + 32] = (.12, .19, .27) if rng.random() > .25 else (.95, .75, .35)
    for name, img in dict(plaster=plaster, concrete=concrete, asphalt=asphalt, wood=wood,
                          tile=tile, brick=brick, facade=facade).items():
        imsave(f"{out}/{name}.png", img)


if __name__ == "__main__":
    main()
