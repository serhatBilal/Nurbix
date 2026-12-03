//! The header variables of a drawing, read as far as INSUNITS.

use crate::bits::Bits;

#[derive(Clone, Copy)]
pub(crate) enum T {
    B,
    Bs,
    Bl,
    Bll,
    Bd,
    Rc,
    Rl,
    Rd2,
    Bd3,
    Tv,
    H,
    Cmc,
}

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Mark {
    Plain,
    Insunits,
    Handseed,
}

pub(crate) struct F(pub T, pub u32, pub u32, pub Mark);

use Mark::*;
use T::*;

/// The header variables up to INSUNITS (ODA Open Design Specification 5.4.1, chapter 9), as
/// (type, first version, last version, mark); versions as 13, 14, 15 (R2000), 18 (R2004),
/// 21 (R2007), 24 (R2010), 27 (R2013), 32 (R2018). Generated from the specification's list;
/// corrected where files disagree (the size in bits is in R2010+ too).
pub(crate) const HEADER: &[F] = &[
    F(Rl, 21, 99, Plain),    // Size
    F(Bll, 27, 99, Plain),   // Variabele
    F(Bd, 0, 99, Plain),     // Unknown,
    F(Bd, 0, 99, Plain),     // Unknown,
    F(Bd, 0, 99, Plain),     // Unknown,
    F(Bd, 0, 99, Plain),     // Unknown,
    F(Tv, 0, 99, Plain),     // Unknown
    F(Tv, 0, 99, Plain),     // Unknown
    F(Tv, 0, 99, Plain),     // Unknown
    F(Tv, 0, 99, Plain),     // Unknown
    F(Bl, 0, 99, Plain),     // Unknown
    F(Bl, 0, 99, Plain),     // Unknown
    F(Bs, 13, 14, Plain),    // Unknown
    F(H, 0, 15, Plain),      // Handle
    F(B, 0, 99, Plain),      // DIMASO
    F(B, 0, 99, Plain),      // DIMSHO
    F(B, 13, 14, Plain),     // DIMSAV
    F(B, 0, 99, Plain),      // PLINEGEN
    F(B, 0, 99, Plain),      // ORTHOMODE
    F(B, 0, 99, Plain),      // REGENMODE
    F(B, 0, 99, Plain),      // FILLMODE
    F(B, 0, 99, Plain),      // QTEXTMODE
    F(B, 0, 99, Plain),      // PSLTSCALE
    F(B, 0, 99, Plain),      // LIMCHECK
    F(B, 13, 14, Plain),     // BLIPMODE
    F(B, 18, 99, Plain),     // Undocumented
    F(B, 0, 99, Plain),      // USRTIMER
    F(B, 0, 99, Plain),      // SKPOLY
    F(B, 0, 99, Plain),      // ANGDIR
    F(B, 0, 99, Plain),      // SPLFRAME
    F(B, 13, 14, Plain),     // ATTREQ
    F(B, 13, 14, Plain),     // ATTDIA
    F(B, 0, 99, Plain),      // MIRRTEXT
    F(B, 0, 99, Plain),      // WORLDVIEW
    F(B, 13, 14, Plain),     // WIREFRAME
    F(B, 0, 99, Plain),      // TILEMODE
    F(B, 0, 99, Plain),      // PLIMCHECK
    F(B, 0, 99, Plain),      // VISRETAIN
    F(B, 13, 14, Plain),     // DELOBJ
    F(B, 0, 99, Plain),      // DISPSILH
    F(B, 0, 99, Plain),      // PELLIPSE
    F(Bs, 0, 99, Plain),     // PROXYGRAPHICS
    F(Bs, 13, 14, Plain),    // DRAGMODE
    F(Bs, 0, 99, Plain),     // TREEDEPTH
    F(Bs, 0, 99, Plain),     // LUNITS
    F(Bs, 0, 99, Plain),     // LUPREC
    F(Bs, 0, 99, Plain),     // AUNITS
    F(Bs, 0, 99, Plain),     // AUPREC
    F(Bs, 13, 14, Plain),    // OSMODE
    F(Bs, 0, 99, Plain),     // ATTMODE
    F(Bs, 13, 14, Plain),    // COORDS
    F(Bs, 0, 99, Plain),     // PDMODE
    F(Bs, 13, 14, Plain),    // PICKSTYLE
    F(Bl, 18, 99, Plain),    // Unknown
    F(Bl, 18, 99, Plain),    // Unknown
    F(Bl, 18, 99, Plain),    // Unknown
    F(Bs, 0, 99, Plain),     // USERI1
    F(Bs, 0, 99, Plain),     // USERI2
    F(Bs, 0, 99, Plain),     // USERI3
    F(Bs, 0, 99, Plain),     // USERI4
    F(Bs, 0, 99, Plain),     // USERI5
    F(Bs, 0, 99, Plain),     // SPLINESEGS
    F(Bs, 0, 99, Plain),     // SURFU
    F(Bs, 0, 99, Plain),     // SURFV
    F(Bs, 0, 99, Plain),     // SURFTYPE
    F(Bs, 0, 99, Plain),     // SURFTAB1
    F(Bs, 0, 99, Plain),     // SURFTAB2
    F(Bs, 0, 99, Plain),     // SPLINETYPE
    F(Bs, 0, 99, Plain),     // SHADEDGE
    F(Bs, 0, 99, Plain),     // SHADEDIF
    F(Bs, 0, 99, Plain),     // UNITMODE
    F(Bs, 0, 99, Plain),     // MAXACTVP
    F(Bs, 0, 99, Plain),     // ISOLINES
    F(Bs, 0, 99, Plain),     // CMLJUST
    F(Bs, 0, 99, Plain),     // TEXTQLTY
    F(Bd, 0, 99, Plain),     // LTSCALE
    F(Bd, 0, 99, Plain),     // TEXTSIZE
    F(Bd, 0, 99, Plain),     // TRACEWID
    F(Bd, 0, 99, Plain),     // SKETCHINC
    F(Bd, 0, 99, Plain),     // FILLETRAD
    F(Bd, 0, 99, Plain),     // THICKNESS
    F(Bd, 0, 99, Plain),     // ANGBASE
    F(Bd, 0, 99, Plain),     // PDSIZE
    F(Bd, 0, 99, Plain),     // PLINEWID
    F(Bd, 0, 99, Plain),     // USERR1
    F(Bd, 0, 99, Plain),     // USERR2
    F(Bd, 0, 99, Plain),     // USERR3
    F(Bd, 0, 99, Plain),     // USERR4
    F(Bd, 0, 99, Plain),     // USERR5
    F(Bd, 0, 99, Plain),     // CHAMFERA
    F(Bd, 0, 99, Plain),     // CHAMFERB
    F(Bd, 0, 99, Plain),     // CHAMFERC
    F(Bd, 0, 99, Plain),     // CHAMFERD
    F(Bd, 0, 99, Plain),     // FACETRES
    F(Bd, 0, 99, Plain),     // CMLSCALE
    F(Bd, 0, 99, Plain),     // CELTSCALE
    F(Tv, 13, 18, Plain),    // MENUNAME
    F(Bl, 0, 99, Plain),     // TDCREATE
    F(Bl, 0, 99, Plain),     // TDCREATE
    F(Bl, 0, 99, Plain),     // TDUPDATE
    F(Bl, 0, 99, Plain),     // TDUPDATE
    F(Bl, 18, 99, Plain),    // Unknown
    F(Bl, 18, 99, Plain),    // Unknown
    F(Bl, 18, 99, Plain),    // Unknown
    F(Bl, 0, 99, Plain),     // TDINDWG
    F(Bl, 0, 99, Plain),     // TDINDWG
    F(Bl, 0, 99, Plain),     // TDUSRTIMER
    F(Bl, 0, 99, Plain),     // TDUSRTIMER
    F(Cmc, 0, 99, Plain),    // CECOLOR
    F(H, 0, 99, Handseed),   // HANDSEED
    F(H, 0, 99, Plain),      // CLAYER
    F(H, 0, 99, Plain),      // TEXTSTYLE
    F(H, 0, 99, Plain),      // CELTYPE
    F(H, 21, 99, Plain),     // CMATERIAL
    F(H, 0, 99, Plain),      // DIMSTYLE
    F(H, 0, 99, Plain),      // CMLSTYLE
    F(Bd, 15, 99, Plain),    // PSVPSCALE
    F(Bd3, 0, 99, Plain),    // INSBASE
    F(Bd3, 0, 99, Plain),    // EXTMIN
    F(Bd3, 0, 99, Plain),    // EXTMAX
    F(Rd2, 0, 99, Plain),    // LIMMIN
    F(Rd2, 0, 99, Plain),    // LIMMAX
    F(Bd, 0, 99, Plain),     // ELEVATION
    F(Bd3, 0, 99, Plain),    // UCSORG
    F(Bd3, 0, 99, Plain),    // UCSXDIR
    F(Bd3, 0, 99, Plain),    // UCSYDIR
    F(H, 0, 99, Plain),      // UCSNAME
    F(H, 15, 99, Plain),     // PUCSORTHOREF
    F(Bs, 15, 99, Plain),    // PUCSORTHOVIEW
    F(H, 15, 99, Plain),     // PUCSBASE
    F(Bd3, 15, 99, Plain),   // PUCSORGTOP
    F(Bd3, 15, 99, Plain),   // PUCSORGBOTTOM
    F(Bd3, 15, 99, Plain),   // PUCSORGLEFT
    F(Bd3, 15, 99, Plain),   // PUCSORGRIGHT
    F(Bd3, 15, 99, Plain),   // PUCSORGFRONT
    F(Bd3, 15, 99, Plain),   // PUCSORGBACK
    F(Bd3, 0, 99, Plain),    // INSBASE
    F(Bd3, 0, 99, Plain),    // EXTMIN
    F(Bd3, 0, 99, Plain),    // EXTMAX
    F(Rd2, 0, 99, Plain),    // LIMMIN
    F(Rd2, 0, 99, Plain),    // LIMMAX
    F(Bd, 0, 99, Plain),     // ELEVATION
    F(Bd3, 0, 99, Plain),    // UCSORG
    F(Bd3, 0, 99, Plain),    // UCSXDIR
    F(Bd3, 0, 99, Plain),    // UCSYDIR
    F(H, 0, 99, Plain),      // UCSNAME
    F(H, 15, 99, Plain),     // UCSORTHOREF
    F(Bs, 15, 99, Plain),    // UCSORTHOVIEW
    F(H, 15, 99, Plain),     // UCSBASE
    F(Bd3, 15, 99, Plain),   // UCSORGTOP
    F(Bd3, 15, 99, Plain),   // UCSORGBOTTOM
    F(Bd3, 15, 99, Plain),   // UCSORGLEFT
    F(Bd3, 15, 99, Plain),   // UCSORGRIGHT
    F(Bd3, 15, 99, Plain),   // UCSORGFRONT
    F(Bd3, 15, 99, Plain),   // UCSORGBACK
    F(Tv, 15, 99, Plain),    // DIMPOST
    F(Tv, 15, 99, Plain),    // DIMAPOST
    F(B, 13, 14, Plain),     // DIMTOL
    F(B, 13, 14, Plain),     // DIMLIM
    F(B, 13, 14, Plain),     // DIMTIH
    F(B, 13, 14, Plain),     // DIMTOH
    F(B, 13, 14, Plain),     // DIMSE1
    F(B, 13, 14, Plain),     // DIMSE2
    F(B, 13, 14, Plain),     // DIMALT
    F(B, 13, 14, Plain),     // DIMTOFL
    F(B, 13, 14, Plain),     // DIMSAH
    F(B, 13, 14, Plain),     // DIMTIX
    F(B, 13, 14, Plain),     // DIMSOXD
    F(Rc, 13, 14, Plain),    // DIMALTD
    F(Rc, 13, 14, Plain),    // DIMZIN
    F(B, 13, 14, Plain),     // DIMSD1
    F(B, 13, 14, Plain),     // DIMSD2
    F(Rc, 13, 14, Plain),    // DIMTOLJ
    F(Rc, 13, 14, Plain),    // DIMJUST
    F(Rc, 13, 14, Plain),    // DIMFIT
    F(B, 13, 14, Plain),     // DIMUPT
    F(Rc, 13, 14, Plain),    // DIMTZIN
    F(Rc, 13, 14, Plain),    // DIMALTZ
    F(Rc, 13, 14, Plain),    // DIMALTTZ
    F(Rc, 13, 14, Plain),    // DIMTAD
    F(Bs, 13, 14, Plain),    // DIMUNIT
    F(Bs, 13, 14, Plain),    // DIMAUNIT
    F(Bs, 13, 14, Plain),    // DIMDEC
    F(Bs, 13, 14, Plain),    // DIMTDEC
    F(Bs, 13, 14, Plain),    // DIMALTU
    F(Bs, 13, 14, Plain),    // DIMALTTD
    F(H, 13, 14, Plain),     // DIMTXSTY
    F(Bd, 0, 99, Plain),     // DIMSCALE
    F(Bd, 0, 99, Plain),     // DIMASZ
    F(Bd, 0, 99, Plain),     // DIMEXO
    F(Bd, 0, 99, Plain),     // DIMDLI
    F(Bd, 0, 99, Plain),     // DIMEXE
    F(Bd, 0, 99, Plain),     // DIMRND
    F(Bd, 0, 99, Plain),     // DIMDLE
    F(Bd, 0, 99, Plain),     // DIMTP
    F(Bd, 0, 99, Plain),     // DIMTM
    F(Bd, 21, 99, Plain),    // DIMFXL
    F(Bd, 21, 99, Plain),    // DIMJOGANG
    F(Bs, 21, 99, Plain),    // DIMTFILL
    F(Cmc, 21, 99, Plain),   // DIMTFILLCLR
    F(B, 15, 99, Plain),     // DIMTOL
    F(B, 15, 99, Plain),     // DIMLIM
    F(B, 15, 99, Plain),     // DIMTIH
    F(B, 15, 99, Plain),     // DIMTOH
    F(B, 15, 99, Plain),     // DIMSE1
    F(B, 15, 99, Plain),     // DIMSE2
    F(Bs, 15, 99, Plain),    // DIMTAD
    F(Bs, 15, 99, Plain),    // DIMZIN
    F(Bs, 15, 99, Plain),    // DIMAZIN
    F(Bs, 21, 99, Plain),    // DIMARCSYM
    F(Bd, 0, 99, Plain),     // DIMTXT
    F(Bd, 0, 99, Plain),     // DIMCEN
    F(Bd, 0, 99, Plain),     // DIMTSZ
    F(Bd, 0, 99, Plain),     // DIMALTF
    F(Bd, 0, 99, Plain),     // DIMLFAC
    F(Bd, 0, 99, Plain),     // DIMTVP
    F(Bd, 0, 99, Plain),     // DIMTFAC
    F(Bd, 0, 99, Plain),     // DIMGAP
    F(Tv, 13, 14, Plain),    // DIMPOST
    F(Tv, 13, 14, Plain),    // DIMAPOST
    F(Tv, 13, 14, Plain),    // DIMBLK
    F(Tv, 13, 14, Plain),    // DIMBLK1
    F(Tv, 13, 14, Plain),    // DIMBLK2
    F(Bd, 15, 99, Plain),    // DIMALTRND
    F(B, 15, 99, Plain),     // DIMALT
    F(Bs, 15, 99, Plain),    // DIMALTD
    F(B, 15, 99, Plain),     // DIMTOFL
    F(B, 15, 99, Plain),     // DIMSAH
    F(B, 15, 99, Plain),     // DIMTIX
    F(B, 15, 99, Plain),     // DIMSOXD
    F(Cmc, 0, 99, Plain),    // DIMCLRD
    F(Cmc, 0, 99, Plain),    // DIMCLRE
    F(Cmc, 0, 99, Plain),    // DIMCLRT
    F(Bs, 15, 99, Plain),    // DIMADEC
    F(Bs, 15, 99, Plain),    // DIMDEC
    F(Bs, 15, 99, Plain),    // DIMTDEC
    F(Bs, 15, 99, Plain),    // DIMALTU
    F(Bs, 15, 99, Plain),    // DIMALTTD
    F(Bs, 15, 99, Plain),    // DIMAUNIT
    F(Bs, 15, 99, Plain),    // DIMFRAC
    F(Bs, 15, 99, Plain),    // DIMLUNIT
    F(Bs, 15, 99, Plain),    // DIMDSEP
    F(Bs, 15, 99, Plain),    // DIMTMOVE
    F(Bs, 15, 99, Plain),    // DIMJUST
    F(B, 15, 99, Plain),     // DIMSD1
    F(B, 15, 99, Plain),     // DIMSD2
    F(Bs, 15, 99, Plain),    // DIMTOLJ
    F(Bs, 15, 99, Plain),    // DIMTZIN
    F(Bs, 15, 99, Plain),    // DIMALTZ
    F(Bs, 15, 99, Plain),    // DIMALTTZ
    F(B, 15, 99, Plain),     // DIMUPT
    F(Bs, 15, 99, Plain),    // DIMATFIT
    F(B, 21, 99, Plain),     // DIMFXLON
    F(B, 24, 99, Plain),     // DIMTXTDIRECTION
    F(Bd, 24, 99, Plain),    // DIMALTMZF
    F(Tv, 24, 99, Plain),    // DIMALTMZS
    F(Bd, 24, 99, Plain),    // DIMMZF
    F(Tv, 24, 99, Plain),    // DIMMZS
    F(H, 15, 99, Plain),     // DIMTXSTY
    F(H, 15, 99, Plain),     // DIMLDRBLK
    F(H, 15, 99, Plain),     // DIMBLK
    F(H, 15, 99, Plain),     // DIMBLK1
    F(H, 15, 99, Plain),     // DIMBLK2
    F(H, 21, 99, Plain),     // DIMLTYPE
    F(H, 21, 99, Plain),     // DIMLTEX1
    F(H, 21, 99, Plain),     // DIMLTEX2
    F(Bs, 15, 99, Plain),    // DIMLWD
    F(Bs, 15, 99, Plain),    // DIMLWE
    F(H, 0, 99, Plain),      // BLOCK
    F(H, 0, 99, Plain),      // LAYER
    F(H, 0, 99, Plain),      // STYLE
    F(H, 0, 99, Plain),      // LINETYPE
    F(H, 0, 99, Plain),      // VIEW
    F(H, 0, 99, Plain),      // UCS
    F(H, 0, 99, Plain),      // VPORT
    F(H, 0, 99, Plain),      // APPID
    F(H, 0, 99, Plain),      // DIMSTYLE
    F(H, 13, 15, Plain),     // VIEWPORT
    F(H, 0, 99, Plain),      // DICTIONARY
    F(H, 0, 99, Plain),      // DICTIONARY
    F(H, 0, 99, Plain),      // DICTIONARY
    F(Bs, 15, 99, Plain),    // TSTACKALIGN,
    F(Bs, 15, 99, Plain),    // TSTACKSIZE,
    F(Tv, 15, 99, Plain),    // HYPERLINKBASE
    F(Tv, 15, 99, Plain),    // STYLESHEET
    F(H, 15, 99, Plain),     // DICTIONARY
    F(H, 15, 99, Plain),     // DICTIONARY
    F(H, 15, 99, Plain),     // DICTIONARY
    F(H, 18, 99, Plain),     // DICTIONARY
    F(H, 18, 99, Plain),     // DICTIONARY
    F(H, 21, 99, Plain),     // DICTIONARY
    F(H, 27, 99, Plain),     // UNKNOWN
    F(Bl, 15, 99, Plain),    // Flags:
    F(Bs, 15, 99, Insunits), // INSUNITS
];

/// INSUNITS of the header variables starting at byte `start` (None before R2000, which has
/// none). In R2007+ files texts and handles (but HANDSEED) live in streams of their own.
pub(crate) fn insunits(h: &[u8], start: usize, ver: u32) -> Result<Option<i32>, String> {
    if ver < 15 {
        return Ok(None);
    }
    let mut b = Bits::at(h, start);
    for &F(t, lo, hi, mark) in HEADER {
        if ver < lo || ver > hi {
            continue;
        }
        if ver >= 21 && matches!(t, Tv | H) && mark != Handseed {
            continue;
        }
        match t {
            B => {
                b.bit()?;
            }
            Bs => {
                let v = b.bs()?;
                if mark == Insunits {
                    return Ok(Some(v));
                }
            }
            Bl => {
                b.bl()?;
            }
            Bll => {
                b.bll()?;
            }
            Bd => {
                b.bd()?;
            }
            Rc => {
                b.rc()?;
            }
            Rl => {
                b.rl()?;
            }
            Rd2 => {
                b.rd()?;
                b.rd()?;
            }
            Bd3 => {
                b.bd3()?;
            }
            Tv => {
                b.t()?;
            }
            H => {
                b.h()?;
            }
            Cmc => {
                b.bs()?;
                if ver >= 18 {
                    b.bl()?;
                    let f = b.rc()?;
                    if ver < 21 {
                        if f & 1 != 0 {
                            b.t()?;
                        }
                        if f & 2 != 0 {
                            b.t()?;
                        }
                    }
                }
            }
        }
    }
    Ok(None)
}
