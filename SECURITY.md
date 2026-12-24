# Security policy

## Reporting a vulnerability
Please do not open a public issue for a security problem. Use GitHub's private form instead:
**[Report a vulnerability](https://github.com/serhatBilal/Nurbix/security/advisories/new)**
(also under the repository's *Security* tab). Only the maintainer sees it until a fix is out.

Tell what an attacker can do, how to reproduce it (a file that triggers it helps most) and the
version of Nurbix with your operating system. Nurbix is a spare-time project: expect a first
answer within about a week. When the fix is released, the report is published with your name
if you want it there.

## Which versions get fixes
The newest release. Nurbix is in beta, so there are no older branches: a fix comes with the
next version.

## What counts
- A project, CAD, mesh or drawing file (`.nbx`, STEP, IGES, Parasolid, JT, 3DM, DWG/DXF, STL, 3MF …)
  that makes Nurbix run code, write outside the places it should, or read what it should not.
- The program opening, sending or downloading something you did not ask for.
- The published packages or the way they are built.

A file that only makes the program stop with an error, or a wrong shape, is an ordinary bug: open
an [issue](https://github.com/serhatBilal/Nurbix/issues/new/choose).

## Good to know
- Plugins are Python scripts that run with your own rights, like any program you start. Install
  only those you trust.
- `nurbix mcp` lets an AI assistant read and write files wherever it is asked to. Give it to
  assistants you would let do that.
- The program sends nothing by itself. The check for a new version only asks GitHub for the list of
  releases, and can be turned off.
