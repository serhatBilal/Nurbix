# Projects Nurbix's code follows or adapts

Parts of Nurbix follow the approach of, or adapt code from, the open-source projects below
(the module documentation of each part says which). Their licences ask that their copyright
and licence notice go with such code; the texts are here and in THIRD-PARTY-NOTICES.txt.
All of them are compatible with the GNU GPL, version 3.

| Project | Where in Nurbix | Licence used |
|---|---|---|
| cadrs (github.com/rvdende/cadrs) | `brep`: `direct.rs`, `hlr.rs`, `occt.rs`, `round_shell.rs`, `thread.rs` | MIT (of MIT OR Apache-2.0) |
| SolidCraft (github.com/tangency-labs/solidcraft) | `solver`: `cluster.rs`, `construct.rs`; `brep`: `plastic.rs` | MIT (of MIT OR Apache-2.0); no SolidCraft name, logo or icon artwork is used |
| csgrs (github.com/timschmidt/csgrs) | `mesh`: `corefine.rs` | MIT |
| openNURBS (github.com/mcneel/opennurbs) | `threedm` (the .3dm archive layout) | McNeel's permissive notice |
| FerroJT (github.com/jriegel/FerroJT) | `jt` | MIT |

Projects whose ideas only were looked at (FreeCAD, OpenSCAD, LinuxCNC, pycam, OpenCAMLib,
OCCT and others named in comments) gave no code; names of programs and formats are used only
to say what Nurbix reads, writes or does alike.
