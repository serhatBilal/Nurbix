Test files for `nurbix_brep::occt`:

- `occt_box.brep`, `box.brep`, `sphere.brep`, `cone.brep`, `torus_u_seam.brep`: OCCT BRep text
  files from cadrs (`crates/cadrs_kernel/tests/data`), MIT or Apache-2.0.
- `block.FCStd`, `bracket.FCStd`, `knob.FCStd`, `plate.FCStd`: FreeCAD documents from SolidCraft
  (`crates/io/src/native_cad/fixtures`, made by its `make_*_fcstd.py` scripts), MIT or Apache-2.0.
- `cone_hyperbola.brep`, `cone_parabola.brep`: a cone cut along its axis and along one of its
  lines, written by FreeCAD for these tests.
