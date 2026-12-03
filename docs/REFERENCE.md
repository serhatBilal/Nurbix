# Reference parts

`crates/brep/tests/reference.rs` builds each part with the kernel's own operations and compares its volume, area, centre of mass and bounding box with closed forms worked out by hand (prisms, Pappus–Guldin, Steiner's formula, frusta, spherical caps, composite moments). The part is measured from a fine tessellation (chord deviation 1e-5 of its size, normals turning at most 0.02 rad between samples); the tolerance is 3e-4 of the value (volume, area) and of the part's size (centre, box). No expected value was taken from another CAD program.

This file is written by `NURBIX_REFERENCE_WRITE=1 cargo test -p nurbix-brep --test reference`.

**28 / 28 parts pass.** Errors: volume and area relative, centre and box relative to the part's size.

| Part | Result | Volume | Area | Centre | Box | Method | Note |
|---|---|---|---|---|---|---|---|
| 01-box | pass | 0.0e0 | 0.0e0 | 0.0e0 | 0.0e0 | box 40 x 30 x 20: V = abc, A = 2(ab + bc + ca) | 12 triangles |
| 02-cylinder | pass | 5.8e-5 | 2.5e-5 | 5.2e-14 | 0.0e0 | cylinder r 15, h 50: V = pi r^2 h, A = 2 pi r^2 + 2 pi r h | 16080 triangles |
| 03-sphere | pass | 9.4e-5 | 4.7e-5 | 1.6e-12 | 8.2e-6 | sphere r 10: V = 4/3 pi r^3, A = 4 pi r^2 | 186428 triangles |
| 04-cone | pass | 4.0e-5 | 8.9e-5 | 5.7e-6 | 8.2e-6 | cone r 10, h 20: V = pi r^2 h / 3, A = pi r^2 + pi r s, centre h/4 up | 26958 triangles |
| 05-torus | pass | 1.0e-4 | 4.0e-5 | 5.6e-8 | 8.7e-7 | torus R 20, r 5 (Pappus): V = 2 pi^2 R r^2, A = 4 pi^2 R r | 261822 triangles |
| 06-box-through-hole | pass | 3.4e-6 | 2.6e-6 | 8.9e-12 | 0.0e0 | box 60 x 40 x 20 less a centred through cylinder r 6: V = abc - pi r^2 c, A = 2(ab + bc + ca) - 2 pi r^2 + 2 pi r c | 13372 triangles |
| 07-revolve-tube | pass | 3.5e-5 | 1.7e-5 | 8.1e-11 | 1.0e-5 | rectangle x 10..20, y 0..30 revolved 360 deg about Y (Pappus): V = pi (R^2 - r^2) h, A = 2 pi (R^2 - r^2) + 2 pi (R + r) h | 22612 triangles |
| 08-revolve-quarter | pass | 1.3e-5 | 8.2e-6 | – | – | square x 10..20, y 0..10 revolved 90 deg about Y: V = theta/2 (R^2 - r^2) h, A = theta (R^2 - r^2) + theta (R + r) h + 2 h (R - r) | 4034 triangles |
| 09-draft-extrude | pass | 0.0e0 | 1.4e-16 | 5.5e-17 | 0.0e0 | square 40 extruded 30 with a 10 deg draft: frustum of side 40 - 2 h tan 10; V = h/3 (A0 + A1 + sqrt(A0 A1)), sides h / cos 10 slant | 12 triangles |
| 10-tapered-extrude | pass | 4.6e-5 | 2.8e-5 | 8.6e-7 | 1.0e-5 | circle r 20 extruded 30, scaled to 0.5: frustum, V = pi h/3 (R^2 + R r + r^2), A = pi (R^2 + r^2) + pi (R + r) s | 1338 triangles |
| 11-loft | pass | 0.0e0 | 0.0e0 | 0.0e0 | 0.0e0 | rectangle 40 x 20 at z 0 lofted to 20 x 40 at z 30 (prismatoid): V = h/6 (A0 + 4 Am + A1), planar trapezoid sides | 12 triangles |
| 12-sweep | pass | 8.7e-5 | 3.7e-5 | 2.4e-6 | 2.0e-6 | circle r 3 swept along line 30, quarter arc R 20, line 30: two cylinders and a quarter torus (Pappus; torus centre at (R^2 + r^2/4)/R) | 91122 triangles |
| 13-helix-coil | pass | 1.2e-4 | 3.5e-5 | 2.2e-8 | 6.6e-7 | circle r 2 at radius 12 on a screw of pitch 6, one turn (a screw motion keeps volume): V = A 2 pi x n; the screw face by Simpson's rule | 334832 triangles |
| 13b-helix-three-turns | pass | 1.8e-4 | 6.0e-5 | 3.7e-8 | 1.3e-6 | the same circle, 3 turns: V = A 2 pi x n | 509098 triangles |
| 14-fillet-all-edges | pass | 7.0e-6 | 5.3e-6 | 1.5e-13 | 1.3e-16 | box 40 x 30 x 20, every edge rounded r 3 as one fillet = inner box grown by a ball (Steiner): V = abc + 2r(ab + bc + ca) + pi r^2 (a + b + c) + 4/3 pi r^3 | 147378 triangles |
| 15-chamfer-top | pass | 0.0e0 | 0.0e0 | 3.3e-17 | 0.0e0 | box 40 x 30 x 20, the four top edges bevelled 2: lower box + slab of section (40 - 2t)(30 - 2t); mitred trapezoid bevels of width 2 sqrt 2 | 20 triangles |
| 16-fillet-rim | pass | 5.3e-5 | 2.5e-5 | 9.1e-7 | 1.0e-5 | cylinder r 15, h 40, top rim rounded 3: the ring of section r^2 (1 - pi/4) taken away (Pappus; its centre r (10 - 3 pi)/(12 - 3 pi) in from the corner) | 69858 triangles |
| 17-chamfer-rim | pass | 5.0e-5 | 2.3e-5 | 4.9e-6 | 1.0e-5 | cylinder r 15, h 40, top rim bevelled 3: the ring of section r^2/2 taken away (Pappus), a cone frustum of slant r sqrt 2 | 19596 triangles |
| 18-shell-box | pass | 5.3e-16 | 0.0e0 | 1.5e-16 | 0.0e0 | box 50 x 40 x 30 shelled 2 inwards, the top open: the box less the cavity 2..48 x 2..38 x 2..30 | 28 triangles |
| 19-shell-cup | pass | 2.8e-5 | 2.0e-5 | 9.3e-7 | 1.0e-5 | cylinder r 20, h 30 shelled 2 inwards, the top open: less the cylinder r 18 from z 2 | 19868 triangles |
| 20-hole-grid | pass | 5.6e-6 | 2.1e-5 | 3.2e-14 | 0.0e0 | plate 90 x 70 x 5 less 12 through holes r 3 at (15 + 20i, 15 + 20j) | 80892 triangles |
| 21-flange | pass | 3.1e-5 | 7.7e-6 | 2.4e-10 | 1.0e-5 | annulus R 50 / r 15, 10 thick, less 6 holes r 5 on a 35 radius | 54342 triangles |
| 22-union | pass | 2.0e-5 | 8.8e-6 | 4.1e-6 | 0.0e0 | box 40 x 40 x 20 joined with a cylinder r 12, h 40 on the middle of its x = 40 side: box + half cylinder (centre 4r/3pi out) + the cylinder above | 10530 triangles |
| 23-subtract-sphere | pass | 2.7e-5 | 7.0e-6 | 1.4e-6 | 0.0e0 | box 50 x 50 x 20 below z 0 less a sphere r 15 at the origin: the lower hemisphere taken away (its centre 3r/8 down) | 54912 triangles |
| 24-intersect | pass | 4.4e-5 | 2.7e-5 | 1.5e-8 | 1.4e-13 | cube of side 40 about the origin with a sphere R 25: the sphere less six caps of height 5, V = 4/3 pi R^3 - 6 pi h^2 (3R - h)/3 | 59956 triangles |
| 25-holes | pass | 3.9e-6 | 3.1e-6 | 3.4e-7 | 0.0e0 | plate 60 x 40 x 15 less a counterbore (r 7, 5 deep, r 4 through) and a 90 deg countersink (r 6 to 3, r 3 through): cylinders and a frustum | 33102 triangles |
| 26-l-bracket-sketch | pass | 1.2e-16 | 0.0e0 | 2.4e-17 | 0.0e0 | L outline found by the constraint solver from a rough drawing (6 lines, horizontal/vertical, 4 lengths), extruded 20: two rectangles | 20 triangles |
| 27-slot-sketch | pass | 1.3e-5 | 1.4e-5 | 3.4e-14 | 7.2e-15 | slot drawn as two arcs and two lines, solved tangent with radius 6 and 40 between the centres, extruded 10: A = 2rL + pi r^2 | 7220 triangles |
