"""Type hints of the `nurbix` module: solids, booleans, fillets, shells and CAD files.

Lengths are in millimetres and angles in degrees. A `Part` never changes: every operation gives
a new one.
"""

from typing import Dict, List, Literal, Optional, Sequence, Tuple

__version__: str

Point = Tuple[float, float, float]
Point2 = Tuple[float, float]
Plane = Literal["xy", "xz", "yz"]

class Edge:
    """An edge of a part, as `Part.edges` lists it."""

    index: int
    """Its number in the part (what `fillet` and `chamfer` take)."""
    kind: Literal["line", "circle", "ellipse", "curve"]
    start: Point
    end: Point
    midpoint: Point
    length: float
    radius: Optional[float]
    """The radius of a circle, else None."""

class Face:
    """A face of a part, as `Part.faces` lists it."""

    index: int
    """Its number in the part (what `shell` takes as an open face)."""
    kind: Literal["plane", "cylinder", "cone", "sphere", "torus", "surface"]
    area: float
    center: Point
    """The middle of the face (the centre of its triangles)."""
    normal: Point
    """The outward direction at the middle of the face."""
    radius: Optional[float]
    """The radius of a cylinder or sphere, else None."""

class Part:
    """A solid or a surface body."""

    # placing
    def moved(self, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> "Part":
        """The part moved by (dx, dy, dz)."""
    def rotated(self, axis: Point, angle: float, origin: Point = (0.0, 0.0, 0.0)) -> "Part":
        """The part turned by `angle` degrees about the direction `axis` through `origin`."""
    def scaled(self, factor: float) -> "Part":
        """The part scaled by `factor` about the origin."""
    def stretched(self, by: Point, about: Point = (0.0, 0.0, 0.0)) -> "Part":
        """Made larger or smaller by the factors `by` along x, y and z, about a point."""
    def bent(self, angle: float, length: float, start: Point = (0.0, 0.0, 0.0), along: Point = (0.0, 0.0, 1.0), towards: Point = (1.0, 0.0, 0.0)) -> "Part":
        """Bent by `angle` degrees over `length` of it from `start` along `along`, towards `towards`.

        What lies before `start` stays; the lengths through `start` are kept.
        """
    def twisted(self, angle: float, length: float, start: Point = (0.0, 0.0, 0.0), along: Point = (0.0, 0.0, 1.0)) -> "Part":
        """Twisted by `angle` degrees about the line from `start` along `along`, over `length` of it."""
    def tapered(self, factor: float, length: float, start: Point = (0.0, 0.0, 0.0), along: Point = (0.0, 0.0, 1.0)) -> "Part":
        """Evenly narrower (or wider) about the line from `start`: `factor` times as wide after `length`."""
    def drawn_out(self, to: float, length: float, start: Point = (0.0, 0.0, 0.0), along: Point = (0.0, 0.0, 1.0)) -> "Part":
        """With `length` of it from `start` along `along` drawn out (or in) to the length `to`."""
    def mirrored(self, normal: Point, origin: Point = (0.0, 0.0, 0.0)) -> "Part":
        """The exact mirror image across the plane through `origin` with `normal`."""
    def pattern_linear(self, count: int, step: Point) -> List["Part"]:
        """`count` copies along a line, `step` apart; the part first."""
    def pattern_circular(
        self,
        count: int,
        axis: Point = (0.0, 0.0, 1.0),
        angle: float = 360.0,
        origin: Point = (0.0, 0.0, 0.0),
    ) -> List["Part"]:
        """`count` copies round `axis` through `origin` over `angle` degrees (a full turn
        evenly, less with the last at its end); the part first."""

    # booleans
    def union(self, other: "Part") -> "Part": ...
    def cut(self, other: "Part") -> "Part": ...
    def common(self, other: "Part") -> "Part": ...
    def __add__(self, other: "Part") -> "Part": ...
    def __sub__(self, other: "Part") -> "Part": ...
    def __and__(self, other: "Part") -> "Part": ...
    def overlap(self, other: "Part") -> float:
        """The volume this part and `other` share (0 when they do not meet)."""

    # features
    def fillet(
        self, radius: float, edges: Sequence[int], chain: bool = True, smooth: bool = False
    ) -> "Part":
        """Round `edges` (numbers from `edges`); with `chain`, edges meeting a picked one
        tangentially are rounded too; with `smooth`, the faces' curvature runs on into the
        rounds (G2)."""
    def full_round(self, face: int, other: bool = False) -> "Part":
        """The narrow face `face` (a number from `faces`) made the one round that touches it and
        the faces on both sides of it: the two it is narrowest between, or with `other` the
        next two."""
    def wrap(
        self,
        profile: "Profile",
        face: int,
        height: float,
        at: Point,
        x: Optional[Point] = None,
    ) -> "Part":
        """`profile` wrapped round the face `face` (a number from `faces`), lengths kept, about
        the point of it nearest `at`: raised by `height`, sunk where that is negative, with 0
        only drawn on it, which splits the face. The profile's y runs up a round face's axis,
        or its x along `x`."""
    def chamfer(
        self,
        distance: float,
        edges: Sequence[int],
        chain: bool = True,
        second: Optional[float] = None,
        angle: Optional[float] = None,
        swap: bool = False,
    ) -> "Part":
        """Bevel `edges` by `distance`. With `second` (a distance) or `angle` (degrees, from
        the first face) it is not alike on both faces: `distance` is its width on the first
        one, the flat one beside a curved one, or the one that looks more along z (then y,
        x); `swap` exchanges the two."""
    def shell(self, thickness: float, open: Sequence[int] = ()) -> "Part":
        """Hollow to walls of `thickness`, the faces `open` (numbers from `faces`) removed."""
    def repaired(self) -> "Part":
        """A faceted part (from STL, OBJ, 3MF) repaired: points welded, broken triangles
        dropped, wrong-way triangles turned, holes filled."""
    def smoothed(self) -> "Part":
        """A faceted part smoothed (10 Taubin steps)."""
    def deviation(self, points: Sequence[Point], tolerance: float = 0.1) -> Dict[str, float]:
        """How far `points` lie from the part: count, min, max, mean, rms, within."""
    def hole(
        self,
        at: Point,
        diameter: float,
        depth: Optional[float] = None,
        direction: Point = (0.0, 0.0, -1.0),
    ) -> "Part":
        """A round hole drilled from `at` along `direction` (into the material) to `depth`
        (None: through). Raises ValueError when it misses the part."""

    # what it is
    @property
    def volume(self) -> float: ...
    @property
    def area(self) -> float: ...
    @property
    def closed(self) -> bool:
        """Whether its surface closes up (a solid)."""
    @property
    def center(self) -> Optional[Point]:
        """Its centre of mass."""
    @property
    def bounds(self) -> Optional[Tuple[Point, Point]]:
        """Its lowest and highest corners."""
    @property
    def name(self) -> str: ...
    def named(self, name: str) -> "Part":
        """The part under another name (kept in STEP files)."""
    @property
    def edges(self) -> List[Edge]: ...
    @property
    def faces(self) -> List[Face]: ...
    def mesh(self, deflection: Optional[float] = None) -> Tuple[List[Point], List[Tuple[int, int, int]]]:
        """Its triangles: points, and three point numbers per triangle."""

class Profile:
    """A closed outline in a plane, with holes, to extrude or revolve."""

    @staticmethod
    def rectangle(width: float, height: float) -> "Profile":
        """A rectangle from the origin to (width, height)."""
    @staticmethod
    def rounded_rectangle(width: float, height: float, radius: float) -> "Profile": ...
    @staticmethod
    def circle(radius: float, center: Point2 = (0.0, 0.0)) -> "Profile": ...
    @staticmethod
    def regular(sides: int, radius: float) -> "Profile":
        """A regular polygon with its corners on a circle of `radius`."""
    @staticmethod
    def slot(length: float, width: float) -> "Profile":
        """A slot with round ends, `length` overall."""
    @staticmethod
    def polygon(points: Sequence[Point2]) -> "Profile":
        """The outline through `points` (either way round)."""
    def with_hole(self, hole: "Profile") -> "Profile": ...
    def with_circular_hole(self, radius: float, center: Point2) -> "Profile": ...
    @property
    def area(self) -> float: ...
    def extrude(self, depth: float, plane: Plane = "xy", at: Point = (0.0, 0.0, 0.0)) -> Part:
        """The solid raised by `depth` from its plane: "xy" (along +Z), "xz" (the front
        plane, the profile's y up Z, along -Y) or "yz" (x along Y, y up Z, along +X), the
        plane's origin at `at`."""
    def revolve(
        self,
        angle: float = 360.0,
        axis: Literal["x", "y"] = "y",
        plane: Plane = "xy",
        at: Point = (0.0, 0.0, 0.0),
    ) -> Part:
        """The solid turned by `angle` degrees about the profile's x or y axis."""
    def loft(self, depth: float, scale: float = 1.0, twist: float = 0.0, plane: Plane = "xy",
             at: Point = (0.0, 0.0, 0.0)) -> Part:
        """Straight up `depth`, the top scaled by `scale` and turned `twist` degrees."""
    def sweep(self, path: "Path", twist: float = 0.0, end_scale: float = 1.0, plane: Plane = "xy",
              at: Point = (0.0, 0.0, 0.0)) -> Part:
        """Swept along `path` (the profile drawn about the path's start)."""
    def helix(self, pitch: float, turns: float, plane: Plane = "xy",
              at: Point = (0.0, 0.0, 0.0)) -> Part:
        """A coil about the plane's y axis (x: the distance from it), `pitch` a turn."""
    def roof(self, angle: float = 30.0, plane: Plane = "xy", at: Point = (0.0, 0.0, 0.0)) -> Part:
        """A hipped roof: faces sloping at `angle` degrees from every edge."""

class Path:
    """Lines and arcs in a plane, end to end."""

    @staticmethod
    def polyline(points: Sequence[Point2]) -> "Path": ...
    @staticmethod
    def arc(center: Point2, radius: float, start: float, end: float) -> "Path":
        """Counterclockwise when end > start (degrees)."""
    def then(self, other: "Path") -> "Path":
        """This path followed by `other`, which must start where this one ends."""
    @property
    def length(self) -> float: ...

class Sketch:
    """A constrained 2D sketch solved by Nurbix's solver. Geometry and constraints return
    their numbers."""

    def __init__(self) -> None: ...
    def point(self, x: float, y: float) -> int: ...
    def line(self, a: int, b: int) -> int: ...
    def circle(self, center: int, radius: float) -> int: ...
    def arc(self, center: int, start: int, end: int) -> int: ...
    def rectangle(self, x: float, y: float, width: float, height: float) -> List[int]:
        """Four lines (bottom, right, top, left), held horizontal and vertical."""
    def construction(self, line: int) -> None: ...
    def coincident(self, a: int, b: int) -> int: ...
    def horizontal(self, a: int, b: int) -> int: ...
    def vertical(self, a: int, b: int) -> int: ...
    def distance(self, a: int, b: int, d: float) -> int: ...
    def horizontal_distance(self, a: int, b: int, d: float) -> int: ...
    def vertical_distance(self, a: int, b: int, d: float) -> int: ...
    def fix(self, p: int, at: Optional[Point2] = None) -> int: ...
    def on_line(self, p: int, line: int) -> int: ...
    def on_circle(self, p: int, circle: int) -> int: ...
    def midpoint(self, p: int, line: int) -> int: ...
    def parallel(self, a: int, b: int) -> int: ...
    def perpendicular(self, a: int, b: int) -> int: ...
    def collinear(self, a: int, b: int) -> int: ...
    def equal(self, a: int, b: int) -> int: ...
    def length(self, line: int, d: float) -> int: ...
    def radius(self, circle: int, r: float) -> int: ...
    def arc_radius(self, arc: int, r: float) -> int: ...
    def equal_radius(self, a: int, b: int) -> int: ...
    def concentric(self, a: int, b: int) -> int: ...
    def angle(self, a: int, b: int, degrees: float) -> int: ...
    def tangent(self, line: int, circle: int) -> int: ...
    def symmetric(self, a: int, b: int, line: int) -> int: ...
    def distance_to_line(self, p: int, line: int, d: float) -> int: ...
    def solve(self) -> bool:
        """Whether every constraint holds."""
    def dof(self) -> int:
        """Degrees of freedom left (0: fully constrained)."""
    def position(self, p: int) -> Point2: ...
    def profiles(self) -> List[Profile]:
        """The closed loops (holes inside them)."""
    def path(self) -> Optional[Path]:
        """The one open chain, if there is exactly one."""

class Cage:
    """A smooth freeform body by its cage of points, edges and faces, pulled into shape.
    Edges are pairs of points; faces keep their numbers when drawn out or inset."""

    def __init__(self, points: Sequence[Point], faces: Sequence[Sequence[int]]) -> None: ...
    @staticmethod
    def box(x: float, y: float, z: float, parts: Tuple[int, int, int] = (2, 2, 2)) -> "Cage": ...
    @staticmethod
    def ball(radius: float) -> "Cage": ...
    @staticmethod
    def cylinder(radius: float, height: float, round: int = 8, along: int = 3,
                 closed: bool = True) -> "Cage": ...
    @staticmethod
    def ring(major: float, minor: float, round: int = 8, across: int = 4) -> "Cage": ...
    @staticmethod
    def sheet(x: float, y: float, parts: Tuple[int, int] = (4, 3)) -> "Cage": ...
    @staticmethod
    def of(part: Part, sharp: bool = True) -> "Cage":
        """The faces of a part of flat faces as a cage."""
    @property
    def points(self) -> List[Point]: ...
    @property
    def faces(self) -> List[List[int]]: ...
    @property
    def edges(self) -> List[Tuple[int, int]]: ...
    def looking(self, way: Point, angle: float = 30.0) -> List[int]:
        """The faces that look one way, within `angle` degrees."""
    def middle(self, face: int) -> Point: ...
    def line(self, edge: Tuple[int, int]) -> List[Tuple[int, int]]:
        """The edges on from one, end to end."""
    def round(self, faces: Sequence[int]) -> List[Tuple[int, int]]:
        """The edges round faces."""
    def move_by(self, by: Point, faces: Sequence[int] = ..., points: Sequence[int] = ...) -> None: ...
    def turn(self, angle: float, axis: Point = (0, 0, 1), faces: Sequence[int] = ...,
             points: Sequence[int] = ...) -> None: ...
    def scale(self, by: Point, faces: Sequence[int] = ..., points: Sequence[int] = ...) -> None: ...
    def draw_out(self, faces: Sequence[int], by: float) -> None:
        """Faces out, with walls round each group of them."""
    def draw_out_edges(self, edges: Sequence[Tuple[int, int]], by: float) -> List[Tuple[int, int]]: ...
    def inset(self, faces: Sequence[int], by: float = 0.35) -> None: ...
    def take_out(self, faces: Sequence[int]) -> None: ...
    def join(self, a: int, b: int, steps: int = 1) -> None:
        """A tube between two faces: a handle, or a hole right through."""
    def ring_across(self, edge: Tuple[int, int], at: float = 0.5) -> List[Tuple[int, int]]: ...
    def close(self, edge: Tuple[int, int]) -> int: ...
    def sharpen(self, edges: Sequence[Tuple[int, int]], on: bool = True) -> None: ...
    def mirror(self, side: str) -> None:
        """One half made the mirror image of the other: `side` ("+x", "-y" ...) stays."""
    def refine(self) -> None: ...
    def part(self, name: str = "freeform") -> Part:
        """The smooth body: a solid of a closed cage, a surface of an open one."""

def box(x: float, y: float, z: float) -> Part:
    """A box from the origin to (x, y, z)."""
def cylinder(radius: float, height: float) -> Part:
    """A cylinder standing on the origin, up Z."""
def cone(radius: float, height: float) -> Part: ...
def sphere(radius: float) -> Part: ...
def torus(major: float, minor: float) -> Part: ...
def read(path: str) -> List[Part]:
    """The parts of a STEP, IGES, SAT, STL, OBJ or 3MF file (each placement of an assembly its
    own part)."""
def write(path: str, parts: Sequence[Part]) -> None:
    """Write parts, the format by the extension: STEP, IGES and SAT exact; STL, OBJ, 3MF and .glb
    as triangles."""
def pipe(path: Path, radius: float, wall: float = 0.0, plane: Plane = "xy",
         at: Point = (0.0, 0.0, 0.0)) -> Part:
    """A tube along `path` (wall 0: a solid rod)."""
def relief(path: str, width: Optional[float] = None, height: Optional[float] = None,
           base: Optional[float] = None, invert: bool = False) -> Part:
    """A relief from a picture (.png, .jpg) or a table of heights (.csv, .txt)."""
def minkowski(a: Part, b: Part) -> Part:
    """The Minkowski sum of two parts (one convex), faceted."""
Cell = Literal["gyroid", "diamond", "schwarz_p", "lidinoid", "honeycomb", "cubic", "centred",
               "octet", "tetrahedral", "foam"]
def lattice(part: Part, cell: Cell = "gyroid", size: float = 10.0,
            thickness: Optional[float] = None, fills: Optional[float] = None,
            skin: Optional[float] = None, open: Optional[Sequence[int]] = None,
            stretch: Point = (1.0, 1.0, 1.0), joints: float = 0.0, path: Optional[str] = None,
            ) -> Tuple[List[Point], List[Tuple[int, int, int]]]:
    """A lattice in place of the part's inside, as triangles, written to `path` too where one is
    given (.stl, .3mf, .obj, .glb). `thickness` of its walls or struts (by default a tenth of the
    cell) or `fills`, the share of the inside that is material (0.01 to 0.8); `skin`: how thick the
    part stays under its faces (by default 0.15 of the cell, 0: no skin); `open`: the faces without
    one; `joints`: how softly struts run into one another."""
def drawing(parts: Sequence[Part], path: str, title: Optional[str] = None) -> None:
    """A technical drawing written as .pdf, .svg or .dxf."""
Controller = Literal["plain", "grbl", "linuxcnc", "mach3", "fanuc", "haas"]
def rough_gcode(parts: Sequence[Part], tool_diameter: float = 6.0, stepover: float = 0.4,
                stepdown: float = 2.0, allowance: float = 0.0, feed: float = 800.0,
                plunge_feed: float = 200.0, spindle: float = 12000.0,
                controller: Controller = "plain") -> str:
    """2.5D roughing from above; check every program before running a machine."""
def finish_gcode(parts: Sequence[Part], tool_diameter: float = 6.0, stepover: float = 0.5,
                 feed: float = 1500.0, plunge_feed: float = 300.0, spindle: float = 15000.0,
                 controller: Controller = "plain") -> str:
    """3-axis ball-end raster finishing from above."""
def drill_gcode(parts: Sequence[Part], feed: float = 150.0, spindle: float = 3000.0,
                controller: Controller = "plain") -> str:
    """Drilling the round holes reachable from above."""
def interference(parts: Sequence[Part]) -> List[Tuple[int, int, float]]:
    """The pairs of `parts` that overlap: (i, j, shared volume), i < j."""
