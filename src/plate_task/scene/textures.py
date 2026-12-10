from __future__ import annotations

import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from ..core.config import ConfigError, EnhancedTexture, TileTexture, load_config

U8 = 255.0
OCTAVES = ((8.0, 0.5), (32.0, 0.3), (128.0, 0.2))


@dataclass(frozen=True)
class TileMaps:
    albedo_srgb: np.ndarray
    roughness: np.ndarray
    normal: np.ndarray


def periodic_noise(n: int, cycles: float, rng: np.random.Generator) -> np.ndarray:
    f = np.fft.fftfreq(n) * n
    radius = np.hypot(*np.meshgrid(f, f, indexing="ij"))
    spectrum = np.fft.fft2(rng.standard_normal((n, n))) * np.exp(-(radius / cycles) ** 2)
    out = np.real(np.fft.ifft2(spectrum))
    return (out - out.mean()) / (out.std() + 1e-12)


def tile_maps(t: TileTexture) -> TileMaps:
    rng = np.random.default_rng(t.seed)
    n = t.tiles * t.px_per_tile
    px_m = t.tile_m / t.px_per_tile
    half_grout_px = t.grout_m / px_m / 2.0
    pos = (np.arange(n) + 0.5) % t.px_per_tile
    edge = np.minimum(pos, t.px_per_tile - pos)
    dist = np.minimum.outer(edge, edge)
    grout = np.clip(half_grout_px + 0.5 - dist, 0.0, 1.0)

    cell = np.arange(n) // t.px_per_tile
    tint = 1.0 + t.tile_jitter * rng.standard_normal((t.tiles, t.tiles))
    per_tile = tint[np.ix_(cell, cell)]
    mottle = sum(w * periodic_noise(n, n / c * 4.0 / t.tiles, rng) for c, w in OCTAVES)
    tile_rgb = np.asarray(t.tile_srgb, float) / U8
    grout_rgb = np.asarray(t.grout_srgb, float) / U8
    shade = per_tile * (1.0 + t.mottle * mottle)
    albedo = tile_rgb[None, None, :] * shade[..., None]
    albedo = albedo * (1.0 - grout[..., None]) + grout_rgb[None, None, :] * grout[..., None]

    rough_noise = 0.04 * periodic_noise(n, n / 16.0, rng)
    roughness = t.tile_roughness + rough_noise
    roughness = roughness * (1.0 - grout) + t.grout_roughness * grout

    height = -grout * t.grout_depth + 0.05 * mottle
    dx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) / 2.0
    dy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) / 2.0
    normal = np.stack([-dx, dy, np.ones_like(height)], axis=-1)
    normal /= np.linalg.norm(normal, axis=-1, keepdims=True)
    return TileMaps(np.clip(albedo, 0.0, 1.0), np.clip(roughness, 0.0, 1.0), normal)


def write_maps(maps: TileMaps, out_dir: Path, name: str) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    images = {
        "albedo": (maps.albedo_srgb * U8)[..., ::-1],
        "roughness": maps.roughness * U8,
        "normal": ((maps.normal * 0.5 + 0.5) * U8)[..., ::-1],
    }
    paths = []
    for kind, img in images.items():
        path = out_dir / f"{name}_{kind}.png"
        if not cv2.imwrite(str(path), np.round(img).astype(np.uint8)):
            raise OSError(f"could not write {path}")
        paths.append(path)
    return paths


def enhance(image: np.ndarray, e: EnhancedTexture) -> np.ndarray:
    smooth = cv2.bilateralFilter(image, e.denoise_px, 25, e.denoise_px)
    blur = cv2.GaussianBlur(smooth, (0, 0), e.sigma_px)
    return cv2.addWeighted(smooth, 1.0 + e.sharpen, blur, -e.sharpen, 0)


def main() -> int:
    try:
        cfg = load_config()
    except ConfigError as e:
        print(f"✗ config: {e}")
        return 1
    look = cfg.scene.authoring.look
    out_dir = cfg.path(look.textures_dir)
    for name, spec in look.textures.items():
        for path in write_maps(tile_maps(spec), out_dir, name):
            print(f"✓ textures: {path}")
    for name, spec in look.enhanced_textures.items():
        src = cfg.path(spec.source)
        image = cv2.imread(str(src), cv2.IMREAD_COLOR)
        if image is None:
            print(f"✗ textures: cannot read {src}")
            return 1
        path = out_dir / name
        if not cv2.imwrite(str(path), enhance(image, spec)):
            print(f"✗ textures: cannot write {path}")
            return 1
        print(f"✓ textures: {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
