"""Generate the static groove and a free closed rod. All distances are meters."""

from math import atan2, cos, pi, sin, tau

HALF_X, HALF_Y, TOP = 0.030, 0.023, 0.008
INNER, OUTER = 0.01225, 0.01625
DEPTH = {"A": 0.00270, "B": 0.00320, "C": 0.00350}
RADIUS, SECTION = 0.01426, 0.001765
MASS, YOUNG = 0.001, 3e6
MESHES = (48, 96, 192)
TIMESTEPS = (0.0001, 0.00005, 0.000025)
DEVELOPMENT = ("A", "B")
CONTACT = 'friction="0.45 0.0001 0.00001" solref="0.0003 1" solimp="0.95 0.95 0.001"'


def numbers(values):
    return " ".join(f"{x:.13g}" for x in values)


def rim(depth):
    # Each wedge ends exactly on a rectangle edge. Splitting at the four
    # corners keeps every prism convex, so collision never fills the groove.
    corner = atan2(HALF_Y, HALF_X)
    quarter = [corner * i / 13 for i in range(13)]
    quarter += [corner + (pi / 2 - corner) * i / 19 for i in range(20)]
    upper = quarter + [pi - a for a in reversed(quarter[:-1])]
    angles = upper[:-1] + [pi + a for a in upper]
    # Balance the largest inward chord and outward vertex errors (< 2.7 µm).
    radius = 2 * OUTER / (1 + cos(corner / 26))
    for a, b in zip(angles, angles[1:]):
        corners = []
        for angle in (a, b):
            x, y = cos(angle), sin(angle)
            extent = 1 / max(abs(x) / HALF_X, abs(y) / HALF_Y)
            corners.extend([(x * radius, y * radius), (x * extent, y * extent)])
        yield numbers(v for z in (0, depth) for x, y in corners for v in (x, y, z))


def ring(z, nodes):
    # At these resolutions adjacent capsules overlap by design. Direct
    # topology closes the seam without duplicating a vertex. Disable self-
    # contact only for the un-folded calibration cases.
    angles = [tau * i / nodes for i in range(nodes)]
    points = numbers(v for a in angles for v in (RADIUS*cos(a), RADIUS*sin(a), z))
    elements = " ".join(f"{i} {(i+1) % nodes}" for i in range(nodes))

    # A first approximation for axial compliance. Match the static extension
    # (1-d) * timeconst² * force / reduced_mass to force / (EA/L).
    # The coupled solver changes effective mass. Validate this separately.
    length = 2 * RADIUS * sin(pi / nodes)
    stiffness = YOUNG * pi * SECTION**2 / length
    timeconst = 0.00025
    d = 1 - (MASS / (2 * nodes)) / (timeconst**2 * stiffness)
    return f"""
    <flexcomp name="ring" type="direct" dim="1" point="{points}" element="{elements}"
              radius="{SECTION}" mass="{MASS}" rgba=".055 .068 .075 1">
      <contact selfcollide="none" {CONTACT}/>
      <edge equality="true" solref="{timeconst} 1" solimp="{d} {d} .001"/>
      <elasticity young="{YOUNG}" poisson=".45" damping=".0002"/>
    </flexcomp>"""


def fixture(plate="A", nodes=48):
    """Return MJCF asset and worldbody fragments for a development fixture."""
    if plate not in DEVELOPMENT:
        raise ValueError("Only development plates A and B are enabled")
    if type(nodes) is not int or nodes not in MESHES:
        raise ValueError("Expected 48, 96 or 192 ring nodes")
    depth = DEPTH[plate]
    floor = TOP - depth
    assets = ['<material name="aluminum" rgba=".64 .68 .72 1" specular=".42" shininess=".32"/>']
    surface = f'material="aluminum" {CONTACT}'
    geoms = [
        f'<geom name="groove_floor" type="box" size="{HALF_X} {HALF_Y} {floor/2}" '
        f'pos="0 0 {floor/2}" {surface}/>',
        f'<geom name="island" type="cylinder" size="{INNER} {depth/2}" '
        f'pos="0 0 {floor + depth/2}" {surface}/>',
    ]
    for index, vertices in enumerate(rim(depth)):
        assets.append(f'<mesh name="rim_{index}" vertex="{vertices}"/>')
        geoms.append(f'<geom type="mesh" mesh="rim_{index}" pos="0 0 {floor}" {surface}/>')
    body = '<body name="plate">' + "".join(geoms) + "</body>"
    return "".join(assets), body + ring(floor + SECTION, nodes)


def validation_xml(plate, nodes, timestep):
    if timestep not in TIMESTEPS:
        raise ValueError("Expected a validation timestep in seconds")
    assets, bodies = fixture(plate, nodes)
    return f"""<mujoco model="seal_{plate}">
      <option integrator="discrete" solver="Newton" timestep="{timestep}"/>
      <asset>{assets}</asset>
      <worldbody>{bodies}</worldbody>
    </mujoco>"""
