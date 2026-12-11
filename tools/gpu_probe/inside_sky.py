"""Render an inside-sky grid with view-path extinction as a diagnostic control."""

import argparse
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
import yaml


@dataclass(frozen=True)
class Atmosphere:
    name: str
    radius: float
    height: float
    rayleigh_height: float
    mie_height: float
    rayleigh: np.ndarray
    mie: np.ndarray
    mie_g: float
    mie_absorption: float | np.ndarray = 0.0
    ozone_absorption: np.ndarray | None = None


def earth_reference():
    # Hillaire 2020, Table 1. Lengths in metres, coefficients in inverse metres.
    return Atmosphere(
        "Earth", 6_360_000, 100_000, 8000, 1200,
        np.array([5.802, 13.558, 33.1]) * 1e-6,
        np.full(3, 3.996e-6), 0.8, 0.444e-6,
        np.array([0.650, 1.881, 0.085]) * 1e-6,
    )



def cornell_reference():
    # Bruneton 2017, section III-D. Samples are ordered 680, 550, 440 nm.
    wavelengths_micrometres = np.array([0.680, 0.550, 0.440])
    aerosol_extinction = 0.04 * wavelengths_micrometres**-0.8 / 1200
    # Penndorf's values at 0 C, corrected to 15 C as in the benchmark.
    rayleigh = np.array([5.178, 12.26, 30.60]) * 1e-6 * (273.16 / 288.16)
    return replace(earth_reference(),
                   name="Earth, Cornell fit", rayleigh=rayleigh,
                   mie=0.8 * aerosol_extinction, mie_absorption=0.2 * aerosol_extinction,
                   mie_g=0.7, ozone_absorption=None)


def load_atmosphere(path):
    body = yaml.safe_load(path.read_text(encoding="utf-8"))
    config = body["atmosphere"]
    properties = config["material"]["properties"]
    pressure = config["sea_level_pressure"]
    absorption = properties.get("_MieAbsorptionCoeff", {"value": [0, 0, 0]})["value"]
    return Atmosphere(
        body["name"], body["radius"] * 1000, config["height"] * 1000,
        properties["_RayleighScaleHeight"]["value"],
        properties["_MieScaleHeight"]["value"],
        np.array(properties["_RayleighScatteringCoeff"]["value"][:3]) * pressure,
        np.array(properties["_MieScatteringCoeff"]["value"][:3]) * pressure,
        properties["_MiePhaseG"]["value"],
        mie_absorption=np.array(absorption[:3]) * pressure,
    )


def fisheye(size, max_zenith):
    axis = (np.arange(size) + 0.5) * 2 / size - 1
    x, y = np.meshgrid(axis, -axis)
    radius = np.hypot(x, y)
    zenith = radius * max_zenith
    scale = max_zenith * np.sinc(zenith / np.pi)
    return np.stack((scale * x, scale * y, np.cos(zenith)), axis=-1), radius <= 1



def sun_visibility(radius_squared, sun_projection, planet_radius):
    horizon_projection = -np.sqrt(np.maximum(0, radius_squared - planet_radius**2))
    relative_cosine = (sun_projection - horizon_projection) / np.sqrt(radius_squared)
    # Match the angular fade in planet/atmosphere.hlsl.
    fade_width = 0.01
    edge = np.clip((relative_cosine + fade_width) / (2 * fade_width), 0, 1)
    return edge**2 * (3 - 2 * edge)


def render_sky(atmosphere, altitude, sun_elevation, directions, circle, steps):
    observer_radius = atmosphere.radius + altitude
    outer_radius = atmosphere.radius + atmosphere.height
    zenith_cosine = directions[..., 2]
    projection = observer_radius * zenith_cosine
    impact_squared = observer_radius**2 - projection**2
    hits_ground = (projection < 0) & (impact_squared <= atmosphere.radius**2)
    visible = circle & ~hits_ground
    rays = directions[visible]

    projection = projection[visible, None]
    impact_squared = impact_squared[visible, None]
    exit_distance = np.sqrt(outer_radius**2 - impact_squared) - projection
    tangent_distance = np.maximum(-projection, 0)
    sun_elevation = np.deg2rad(sun_elevation)
    sun = np.array([0, np.cos(sun_elevation), np.sin(sun_elevation)])
    # Incoming solar photons travel opposite the Sun vector. The view ray also
    # points opposite the photons arriving at the observer.
    cos_theta = (rays @ sun)[:, None]
    rayleigh_phase = 3 * (1 + cos_theta**2) / (16 * np.pi)
    g = atmosphere.mie_g
    mie_phase = (1 - g**2) / (4 * np.pi * (1 + g**2 - 2 * g * cos_theta)**1.5)

    transmittance = np.ones((len(rays), 3))
    radiance = np.zeros_like(transmittance)
    # Place more samples around the lowest point on the ray. Integrate in
    # camera-to-sky order, including the descent for rays below horizontal.
    bounds = np.linspace(0, 1, steps + 1) ** 3
    segments = (
        tangent_distance * (1 - bounds[::-1]),
        tangent_distance + (exit_distance - tangent_distance) * bounds,
    )
    for edges in segments:
        for index in range(steps):
            distance = (edges[:, index:index + 1] + edges[:, index + 1:index + 2]) / 2
            step = edges[:, index + 1:index + 2] - edges[:, index:index + 1]
            radius_squared = impact_squared + (projection + distance)**2
            height = np.maximum(0, np.sqrt(radius_squared) - atmosphere.radius)
            rayleigh_depth = np.exp(-height / atmosphere.rayleigh_height) * step * atmosphere.rayleigh
            aerosol_column = np.exp(-height / atmosphere.mie_height) * step
            mie_depth = aerosol_column * atmosphere.mie
            extinction = rayleigh_depth + mie_depth + aerosol_column * atmosphere.mie_absorption
            if atmosphere.ozone_absorption is not None:
                ozone_density = np.maximum(0, 1 - np.abs(height - 25_000) / 15_000)
                extinction += ozone_density * step * atmosphere.ozone_absorption
            weight = np.divide(-np.expm1(-extinction), extinction,
                               out=np.ones_like(extinction), where=extinction > 0)

            sun_projection = observer_radius * sun[2] + distance * cos_theta
            daylight = sun_visibility(radius_squared, sun_projection, atmosphere.radius)
            source = rayleigh_phase * rayleigh_depth + mie_phase * mie_depth
            radiance += transmittance * weight * source * daylight
            transmittance *= np.exp(-extinction)

    result = np.zeros((*circle.shape, 3))
    # Unit solar intensity in the same diffuse-light units as the map shader.
    result[visible] = np.pi * radiance
    return result, visible


def display_rgb(linear):
    linear = np.clip(linear, 0, 1)
    srgb = np.where(linear <= 0.0031308, 12.92 * linear, 1.055 * linear**(1 / 2.4) - 0.055)
    return np.rint(srgb * 255).astype(np.uint8)


def main():
    default_body = Path(__file__).resolve().parents[2] / "assets/celestialbodies/Hamswell/Hamswell.yaml"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="output PNG")
    profile = parser.add_mutually_exclusive_group()
    profile.add_argument("--body", type=Path, default=default_body, help="body YAML")
    profile.add_argument("--earth", action="store_true", help="use the Earth clear-sky reference")
    profile.add_argument("--cornell", action="store_true", help="use the Cornell-fitted Earth profile")
    parser.add_argument("--altitudes", type=float, nargs="+", default=[0, 2, 8], metavar="KM")
    parser.add_argument("--sun-elevations", type=float, nargs="+", default=[10, 35, 75], metavar="DEG")
    parser.add_argument("--size", type=int, default=288, help="panel diameter in pixels")
    parser.add_argument("--steps", type=int, default=64, help="integration steps per ray segment")
    args = parser.parse_args()
    if args.cornell:
        atmosphere = cornell_reference()
    elif args.earth:
        atmosphere = earth_reference()
    else:
        atmosphere = load_atmosphere(args.body)
    if any(not 0 <= altitude * 1000 < atmosphere.height for altitude in args.altitudes):
        parser.error("each altitude must be within the atmosphere")
    if any(not -90 <= elevation <= 90 for elevation in args.sun_elevations):
        parser.error("Sun elevations must be between -90 and 90 degrees")
    if args.size < 96 or args.steps < 1:
        parser.error("size must be at least 96 and steps must be positive")

    size = args.size
    # Fixed angular scale across panels. Include the depressed horizon even at
    # the top of this atmosphere, and mask the ground at each observer altitude.
    shell_horizon = np.pi - np.arcsin(atmosphere.radius / (atmosphere.radius + atmosphere.height))
    max_zenith = max(np.deg2rad(104), shell_horizon)
    directions, circle = fisheye(size, max_zenith)
    left, top, gap = 80, 113, 12
    width = max(730, left + len(args.sun_elevations) * (size + gap) + 8)
    height = top + len(args.altitudes) * (size + gap) + 6
    grid = Image.new("RGB", (width, height), "#131925")
    draw = ImageDraw.Draw(grid)
    title = ImageFont.load_default(size=27)
    label = ImageFont.load_default(size=17)
    light, muted = "#eef3fa", "#acbbcf"
    draw.text((22, 12), f"{atmosphere.name} from inside the atmosphere", font=title, fill=light)
    draw.text((22, 49), "Zenith at center · horizon at sky edge · Sun toward top · fixed exposure",
              font=label, fill=muted)

    for column, elevation in enumerate(args.sun_elevations):
        x = left + column * (size + gap)
        draw.text((x + size / 2, 91), f"Sun {elevation:g}°", font=label, fill=light, anchor="mm")
    for row, altitude in enumerate(args.altitudes):
        y = top + row * (size + gap)
        draw.text((left - 12, y + size / 2), f"{altitude:g} km",
                  font=label, fill=light, anchor="rm")
        for column, elevation in enumerate(args.sun_elevations):
            x = left + column * (size + gap)
            linear, visible = render_sky(atmosphere, altitude * 1000, elevation,
                                         directions, circle, args.steps)
            panel = Image.new("RGB", (size, size), "#080b11")
            panel.paste(Image.fromarray(display_rgb(linear)), mask=Image.fromarray(visible))
            grid.paste(panel, (x, y), Image.fromarray(circle))
            print(f"{altitude:g} km, Sun {elevation:g}°: "
                  f"zenith linear RGB {linear[size // 2, size // 2].round(5)}")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    grid.save(args.output)


if __name__ == "__main__":
    main()
