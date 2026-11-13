"""
m02 chain — the gantry's joint parts (pure part functions).

Cheap-tier bodies for the joints that hang the gantry on m05's two
through-deck columns, placed and claimed by `assembly.py`. Four kinds,
split by whether a standard 90° 2020 bracket fits the geometry:

- `corner_bracket` — a bought 2020 corner bracket, where two members
  meet square: S2's stem on V_4's +Y face (top and both sides — the
  bottom corner is where the brace collar sits), the stem's T onto
  its bar, and S3's cross halves onto the prop bar. Bought, not
  inspected.
- `post_seat` — printed. Each prop bar lies square across its
  column's end (an end-tap joint, indifferent to yaw) but yawed to the
  column's faces — S1 on V_5 by ~42°, S3 on V_4 by ~13°: the bar
  points at the stage axis, so it only bends, and the faces are fixed
  by the hex frame — so no corner bracket lands under it. The seat
  stands in for those brackets, and its wide top is the bowl's one
  saddle against rolling about the bar (a 2020 is ~10× softer in
  twist than in bending). A cap sockets over the column's top
  SEAT_SOCKET_H and cradles the bar in a channel at the bar's azimuth;
  the column's end face and the channel floor are one plane, so the
  bar still bears on the aluminium. The channel's side walls double
  as the saddle the structure pass wanted under the plate (a 20 mm
  line becomes SEAT_OD), and the cap is cut flat across the bar at
  ±SEAT_FLAT_HALF so the walls end WALL thick instead of feathering
  into the round. Where the column's corners poke past the
  channel walls the socket's ceiling is roofed at SEAT_ROOF_TAPER
  from vertical, so printed socket-down nothing faces down.
- `brace_head` — printed. A collar on V_4 at the brace node with one
  U-channel per brace, each descending at the brace's angle, its
  inner end a vertical stop the brace's (vertical) end face bears
  on. The gusset under each channel runs down to one flat bottom
  shared with the collar, so printed bottom-down nothing faces down.
  The volume is the cheap tier's — hollowing is later.
- `brace_foot` — printed. The same U-channel-and-stop on the deck at
  V_3 / V_5, rising toward V_4; flat on the deck, nothing faces down.
  V_3's runs over its column axis with a flange behind; V_5's starts
  clear of the post and its vertex bracket (`params.py`). V_3's is
  bolted down its column's axis into the column's tapped bore, the
  washer in a seat cut through the block to the flange; V_5's takes a
  heat-set insert in its underside for a screw up through m05's
  bracket arm and deck (`InsertHole`). The screws and washers are
  bd_warehouse's (`cap_screw`, `washer`), bought.

Frames (all +Z up, chain axes):
    post_seat    origin = column axis at the column's END face; the
                 channel floor is z = 0; socket below, cradle above.
    corner_bracket  the corner line is local Y through the origin;
                 leg A lies on the z = 0 face along +X, leg B on the
                 x = 0 face along +Z. Place with
                 `Plane(origin=corner, x_dir=a, z_dir=b).location`.
    brace_head   origin = V_4 axis at the node height.
    brace_foot   origin = V_k axis at the deck top; the brace rises
                 along +azimuth.

The brace's end faces (`assembly.py:_brace`) are cut vertical at the
same stop distances these sockets use (`params.py:
BRACE_HEAD_STOP_H` / `BRACE_FOOT_STOP_H`); a socket's channel is the
brace's own prism beyond the stop, so the fit is exact.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import cache
from typing import cast

from bd_warehouse.fastener import HeatSetNut, PlainWasher, SocketHeadCapScrew
from build123d import (
    Align,
    Box,
    Cone,
    Cylinder,
    Keep,
    Part,
    Plane,
    Polygon,
    Pos,
    Rectangle,
    Rot,
    extrude,
)

from .params import BAR_DEPTH, EXT_SIZE

# --- Printed-joint parameters (internal to the joint family) -----------

# fmt: off
WALL = 6.0                       # printed wall around a socket / channel
SEAT_OD = 56.0                   # post seat: round cap over the column
SEAT_SOCKET_H = 40.0             # column engagement below the end face
SEAT_ROOF_TAPER_DEG = 40.0       # from vertical: the socket-ceiling roof
SEAT_ROOF_H = 10.0               # < half-side / tan(taper), so it closes
# fmt: on
# The channel walls are chords of the round cap, so uncut they run out
# to a knife point where they meet it (min_wall 1.245 at alignment
# 0.39, 2026-09-22). Flats square to the bar, this far out along it,
# end every wall WALL thick.
SEAT_FLAT_HALF = math.sqrt((SEAT_OD / 2.0) ** 2 - (EXT_SIZE / 2.0 + WALL) ** 2)  # ≈ 22.98
BRACKET_LEG = 20.0  # 2020 corner bracket, cheap L
BRACKET_W = 17.0
BRACKET_T = 4.0
# fmt: off
COLLAR_OD = EXT_SIZE + 2.0 * WALL                                  # 32
CHANNEL_W = EXT_SIZE + 2.0 * WALL                                  # 32
BRACE_ENGAGE = 30.0              # channel length past the stop, horizontal
# fmt: on


@dataclass(frozen=True)
class InsertHole:
    """A heat-set insert's blind hole up from a foot's deck face:
    `out` along the foot's azimuth from the column axis, `hole_d` wide,
    `depth` deep to where its cone roof (`roof_deg` from vertical)
    starts, with at least `wall` of the foot round it (the insert
    maker's least material thickness)."""

    out: float
    hole_d: float
    depth: float
    roof_deg: float
    wall: float


# --- Parts ---------------------------------------------------------------


def post_seat(bar_az_deg: float, column_rot_deg: float) -> Part:
    """Cap over a column's end cradling a bar at `bar_az_deg`; the
    socket takes the column at `column_rot_deg`."""
    h = SEAT_SOCKET_H + BAR_DEPTH
    body = Pos(0.0, 0.0, BAR_DEPTH - h / 2.0) * Cylinder(SEAT_OD / 2.0, h)
    body = body & Rot(0, 0, bar_az_deg) * (
        Pos(0.0, 0.0, BAR_DEPTH - h / 2.0) * Box(2.0 * SEAT_FLAT_HALF, SEAT_OD + 2.0, h + 2.0)
    )
    socket = Rot(0, 0, column_rot_deg) * (
        Pos(0.0, 0.0, -SEAT_SOCKET_H / 2.0 - 1.0) * Box(EXT_SIZE, EXT_SIZE, SEAT_SOCKET_H + 2.0)
    )
    roof = Rot(0, 0, column_rot_deg) * extrude(
        Rectangle(EXT_SIZE, EXT_SIZE),
        amount=SEAT_ROOF_H,
        taper=SEAT_ROOF_TAPER_DEG,
    )
    channel = Rot(0, 0, bar_az_deg) * (
        Pos(0.0, 0.0, BAR_DEPTH / 2.0 + 0.5) * Box(SEAT_OD + 2.0, EXT_SIZE, BAR_DEPTH + 1.0)
    )
    return body - socket - roof - channel


def corner_bracket() -> Part:
    """Bought 2020 corner bracket as a plain L: leg A on z = 0 along
    +X, leg B on x = 0 along +Z, BRACKET_W wide about the corner
    line (local Y)."""
    leg_a = Pos(BRACKET_LEG / 2.0, 0.0, BRACKET_T / 2.0) * Box(BRACKET_LEG, BRACKET_W, BRACKET_T)
    leg_b = Pos(BRACKET_T / 2.0, 0.0, BRACKET_LEG / 2.0) * Box(BRACKET_T, BRACKET_W, BRACKET_LEG)
    return leg_a + leg_b


def _half_diag(el_deg: float) -> float:
    """Vertical half-extent of a 20 square section on a member
    pitched `el_deg` from horizontal."""
    return (EXT_SIZE / 2.0) / math.cos(math.radians(el_deg))


def _brace_prism_beyond(az_deg: float, el_deg: float, stop_h: float, sign: float, length: float) -> Part:
    """The brace's own 20 × 20 prism along its axis from the origin,
    pitched `sign · el_deg` (−1 descends), kept only past the vertical
    plane `stop_h` out along the azimuth — the socket's channel."""
    prism = (
        Rot(0, 0, az_deg) * Rot(0, -sign * el_deg, 0) * Pos(length / 2.0, 0.0, 0.0) * Box(length, EXT_SIZE, EXT_SIZE)
    )
    c, s = math.cos(math.radians(az_deg)), math.sin(math.radians(az_deg))
    stop = Plane(origin=(stop_h * c, stop_h * s, 0.0), z_dir=(c, s, 0.0))
    return prism.split(stop, keep=Keep.TOP)


def _vertical_strip(az_deg: float, pts_hz: list[tuple[float, float]], width: float = CHANNEL_W) -> Part:
    """Extrude an (h, z) profile — h out along the azimuth, z up —
    symmetric ``width`` across the azimuth line."""
    c, s = math.cos(math.radians(az_deg)), math.sin(math.radians(az_deg))
    pl = Plane(origin=(0.0, 0.0, 0.0), x_dir=(c, s, 0.0), z_dir=(s, -c, 0.0))
    return pl.location * extrude(Polygon(*pts_hz, align=None), amount=width / 2.0, both=True)


def brace_head(
    braces: tuple[tuple[float, float], ...],
    stop_h: float,
    column_rot_deg: float = 0.0,
) -> Part:
    """Collar on the post at the brace node with one channel per
    `(azimuth, descent)` in `braces`, each stopped `stop_h` out.
    Origin at the post axis, node height."""
    s_out = stop_h + BRACE_ENGAGE
    # Lowest channel floor sets the shared flat bottom; the brace's
    # top edge at the column sets the collar's top.
    hd_max = max(_half_diag(el) for _, el in braces)
    z_bottom = min(-s_out * math.tan(math.radians(el)) - _half_diag(el) for _, el in braces) - WALL
    z_top = hd_max + WALL
    collar = Pos(0.0, 0.0, (z_top + z_bottom) / 2.0) * Box(COLLAR_OD, COLLAR_OD, z_top - z_bottom)
    part = collar
    for az, el in braces:
        t, hd = math.tan(math.radians(el)), _half_diag(el)
        gusset = _vertical_strip(
            az,
            [
                (0.0, hd),
                (s_out, -s_out * t + hd),
                (s_out, z_bottom),
                (0.0, z_bottom),
            ],
        )
        part = part + gusset
    for az, el in braces:
        part = part - _brace_prism_beyond(az, el, stop_h, -1.0, 4.0 * s_out)
    column = Rot(0, 0, column_rot_deg) * Box(EXT_SIZE, EXT_SIZE, 4.0 * (z_top - z_bottom))
    return part - column


def brace_foot(
    az_deg: float,
    el_deg: float,
    stop_h: float,
    start_h: float,
    flange: bool,
    bolt: tuple[float, float] | None = None,
    insert: InsertHole | None = None,
) -> Part:
    """Block on the deck from `start_h` out along the azimuth with a
    channel for a brace rising at `el_deg`, stopped `stop_h` out.
    Origin at the column axis on the deck top. `flange` adds a plate
    behind the block over the axis (V_3, where nothing stands on the
    deck).

    `bolt` = (hole Ø, seat Ø) bolts the flanged foot down the column
    axis: a clearance hole through the flange, and a washer seat cut
    down through the block to the flange's top face (z = WALL), so the
    washer bears on the flange. Printed deck face down, the seat's floor
    faces up and its walls are vertical.

    `insert` takes a heat-set insert from below (V_5, screwed up
    through the deck): a blind hole up from the deck face on the
    azimuth. Printed deck face down, its cone roof is the only face
    over the hole, steeper than the overhang limit."""
    s_out = stop_h + BRACE_ENGAGE
    t, hd = math.tan(math.radians(el_deg)), _half_diag(el_deg)
    block = _vertical_strip(
        az_deg,
        [
            (start_h, 0.0),
            (s_out, 0.0),
            (s_out, s_out * t + hd),
            (start_h, start_h * t + hd),
        ],
    )
    if flange:
        block = block + _vertical_strip(
            az_deg,
            [
                (-COLLAR_OD / 2.0, 0.0),
                (start_h + 1.0, 0.0),
                (start_h + 1.0, WALL),
                (-COLLAR_OD / 2.0, WALL),
            ],
        )
    foot = block - _brace_prism_beyond(az_deg, el_deg, stop_h, +1.0, 4.0 * s_out)
    if bolt is not None:
        hole_d, seat_d = bolt
        assert flange, "only the flanged foot sits over its column's axis"
        assert seat_d / 2.0 + WALL <= stop_h, f"washer seat Ø{seat_d} runs into the brace stop {stop_h} out"
        assert seat_d < CHANNEL_W, f"washer seat Ø{seat_d} wider than the {CHANNEL_W} foot"
        h = 4.0 * s_out
        foot = (
            foot
            - Pos(0.0, 0.0, 0.0) * Cylinder(hole_d / 2.0, 4.0 * WALL)
            - Pos(0.0, 0.0, WALL + h / 2.0) * Cylinder(seat_d / 2.0, h)
        )
    if insert is not None:
        r = insert.hole_d / 2.0
        roof_h = r / math.tan(math.radians(insert.roof_deg))
        assert start_h + r + insert.wall <= insert.out <= s_out - r - insert.wall, (
            f"insert hole {insert.out} out leaves less than {insert.wall} to the block's ends ({start_h}, {s_out})"
        )
        floor_z = insert.out * t - hd  # the channel floor over the hole's axis
        assert insert.depth + roof_h + insert.wall <= floor_z, (
            f"insert hole {insert.depth} + roof {roof_h:.2f} leaves less than {insert.wall} "
            f"under the channel floor at {floor_z:.2f}"
        )
        ang = math.radians(az_deg)
        at = Pos(insert.out * math.cos(ang), insert.out * math.sin(ang), 0.0)
        hole = Pos(0.0, 0.0, insert.depth / 2.0 - 1.0) * Cylinder(r, insert.depth + 2.0)
        roof = Pos(0.0, 0.0, insert.depth) * Cone(r, 0.0, roof_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
        foot = foot - at * (hole + roof)
    return foot


def cap_screw(size: str, length: float, fastener_type: str) -> Part:
    """A socket-head cap screw (bought) on its own axis, z = 0 the
    head's underside: head up +Z, shank `length` down −Z —
    bd_warehouse's body, fused with a thread-major-Ø cylinder the
    whole shank's length. Its simple shank is drawn under the thread's
    major Ø; the cylinder is the thread's outer envelope, which the
    hole claims measure. Bought, not inspected."""
    screw = _cap_screw(size, length, fastener_type)
    shank = Pos(0.0, 0.0, -length / 2.0) * Cylinder(screw.thread_diameter / 2.0, length)
    body = screw + shank
    assert len(body.solids()) == 1, f"{size}×{length} screw did not fuse into one body"
    return body  # pyright: ignore[reportReturnType]  # build123d types a boolean as Compound | Wire


def washer(size: str, fastener_type: str) -> Part:
    """A plain washer (bought), standing on z = 0 — bd_warehouse's body."""
    return _washer(size, fastener_type)


@cache
def _cap_screw(size: str, length: float, fastener_type: str) -> SocketHeadCapScrew:
    return SocketHeadCapScrew(size=size, length=length, fastener_type=fastener_type, simple=True)  # pyright: ignore[reportArgumentType]


@cache
def _washer(size: str, fastener_type: str) -> PlainWasher:
    return PlainWasher(size=size, fastener_type=fastener_type)  # pyright: ignore[reportArgumentType]


@cache
def _insert(size: str, fastener_type: str) -> HeatSetNut:
    # bd_warehouse's Literal names two of its table's five makers; the table is what it reads.
    return HeatSetNut(size=size, fastener_type=fastener_type, simple=True)  # pyright: ignore[reportArgumentType]


def _table(part: SocketHeadCapScrew | PlainWasher | HeatSetNut, size: str, column: str) -> float:
    """One figure from a bd_warehouse fastener table: ``column`` of the
    part's own type, for ``size`` (keys compared stripped, as some
    headers carry a trailing space)."""
    table = cast("dict[str, dict[str, str]]", part.fastener_data)  # bd_warehouse leaves the table untyped
    row = {k.strip(): v for k, v in table[size].items()}
    return float(row[f"{part.fastener_type}:{column}"])


def screw_d(size: str, fastener_type: str) -> float:
    """A cap screw's thread major Ø."""
    return _cap_screw(size, 10.0, fastener_type).thread_diameter


def washer_dims(size: str, fastener_type: str) -> tuple[float, float]:
    """A washer's (outer Ø, thickness), off its table."""
    w = _washer(size, fastener_type)
    return _table(w, size, "d2"), _table(w, size, "h")


def insert_dims(size: str, fastener_type: str) -> tuple[float, float, float]:
    """A heat-set insert's (maker's recommended hole Ø, length, least
    material thickness round it)."""
    n = _insert(size, fastener_type)
    return _table(n, size, "dc"), n.nut_thickness, _table(n, size, "material_thickness")


def brace_foot_wedge_edges(
    az_deg: float,
    el_deg: float,
    stop_h: float,
    wall_min_mm: float = 1.5,
) -> Part:
    """The foot's two 48.1°-class edges as a feature solid for
    `printability.py` — measuring geometry, never placed or unioned. A
    vertical face meeting a face parallel to the brace leaves a
    (90° − `el_deg`) edge twice: the stop wall's top ridge (the stop
    face under the block's top) and the channel floor's end lip (the
    floor over the block's end face). Each is a triangular prism the
    channel's width plus ``reach`` each side — at the channel's corners
    a reading leaves the edge sideways onto the side wall's top (foot_3,
    y 10.16 against the channel's 10, 2026-10-15) — whose two faces lie
    on the edge's own two faces out
    to ``wall_min_mm / cos(el)`` from the edge: a ray leaving one face at
    δ from the edge reaches the other after δ·tan(90° − el), at
    δ / sin(el) along it, so that is as far as a reading under
    ``wall_min_mm`` lands. Same arguments as `brace_foot`, same frame.
    Deliberately not the whole block: a thin wall anywhere else on the
    foot traces to no feature and fails."""
    s_out = stop_h + BRACE_ENGAGE
    t, hd = math.tan(math.radians(el_deg)), _half_diag(el_deg)
    reach = wall_min_mm / math.cos(math.radians(el_deg))
    dh, dz = reach * math.cos(math.radians(el_deg)), reach * math.sin(math.radians(el_deg))
    edges = []
    for h, z in ((stop_h, stop_h * t + hd), (s_out, s_out * t - hd)):
        edges.append(
            _vertical_strip(
                az_deg,
                [(h, z), (h, z - reach), (h - dh, z - dz)],
                width=EXT_SIZE + 2.0 * reach,
            )
        )
    return edges[0] + edges[1]
