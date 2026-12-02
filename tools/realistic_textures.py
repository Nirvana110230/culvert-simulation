"""Regenerate the bundled synthetic, tileable surface maps (NumPy and Pillow)."""
from pathlib import Path

import numpy as np
from PIL import Image


def generate(out):
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(122029)
    h, w = 384, 768
    y, x = np.mgrid[0:h, 0:w] / np.array([h, w])[:, None, None]

    def noise(nx, ny):
        grid = rng.uniform(-1, 1, (ny, nx))
        px, py = x*nx, y*ny
        ix, iy = px.astype(int), py.astype(int)
        fx, fy = px-ix, py-iy
        fx, fy = fx*fx*(3-2*fx), fy*fy*(3-2*fy)
        a = (1-fx)*grid[iy, ix] + fx*grid[iy, (ix+1) % nx]
        b = (1-fx)*grid[(iy+1) % ny, ix] + fx*grid[(iy+1) % ny, (ix+1) % nx]
        return a*(1-fy) + b*fy

    def rgb(name, channels):
        Image.fromarray(np.uint8(np.clip(np.stack(channels, -1), 0, 255))).save(out/name)

    grain = 3.1*noise(220, 100) + rng.normal(0, 2.0, (h, w))
    mottle = 9*noise(11, 8) + 4*noise(45, 29) + grain
    streak = np.maximum(0, noise(53, 3) + .55*noise(11, 3)-.12)
    elevation = 1-y
    wet = 1/(1+np.exp(23*(elevation-.21-.035*noise(8, 2))))
    stain = np.maximum(0, noise(9, 4))
    concrete = 133 + mottle - 13*streak - 24*wet - 5*stain
    rgb('concrete.png', (concrete+2, concrete, concrete-4-3*wet))
    facade = 188 + 1.15*mottle - 31*streak - 12*stain
    rgb('facade.png', (facade+3, facade+2, facade-2))
    bed = 98 + 1.2*mottle - 6*noise(17, 9)
    rgb('bed.png', (bed+1, bed, bed-5))
    # A seamless 3.67 x 2.23 m patch with finite, irregular crestlets.
    # Shape the spectrum of independent random fields in several directions.
    # A single plane wave would extend the same bright stripe across the bed.
    width_m, height_m = 3.67, 2.23
    kx = np.fft.rfftfreq(w, width_m/w)[None,:]
    ky = np.fft.fftfreq(h, height_m/h)[:,None]

    def crestlets(length, width, angle):
        along = kx*np.cos(angle) + ky*np.sin(angle)
        across = -kx*np.sin(angle) + ky*np.cos(angle)
        shape = np.exp(-2*np.pi**2*((length*along)**2+(width*across)**2))
        shape *= 1-np.exp(-2*np.pi**2*.15**2*(kx*kx+ky*ky))
        random_phase = np.fft.rfft2(rng.standard_normal((h,w)))
        field = np.fft.irfft2(random_phase*shape, s=(h,w), axes=(0,1))
        return field/field.std()

    height = (.00075*crestlets(.13,.027,1.10) + .00046*crestlets(.064,.022,-.81)
              + .00019*crestlets(.029,.014,.34))
    dx = (np.roll(height, -1, 1)-np.roll(height, 1, 1)) / (2*width_m/w)
    dy = (np.roll(height, -1, 0)-np.roll(height, 1, 0)) / (2*height_m/h)
    norm = np.sqrt(1+dx*dx+dy*dy)
    rgb('ripples.png', tuple(np.rint(127.5*(1+d/norm)) for d in (-dx, -dy, np.ones_like(dx))))


if __name__ == '__main__':
    generate(Path(__file__).resolve().parents[1]/'config'/'surfaces')
