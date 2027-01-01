//! Looks (see [`crate::look`]) in a project file. A picture shown on several faces of a body is
//! there once.

use crate::doc::{face_from, face_to, FaceDto};
use crate::look::{Cover, Finish, Looks, Paint, Pic, Sticker, What};
use nurbix_mesh::look::Pattern;
use serde::{Deserialize, Serialize};
use std::sync::Arc;

#[derive(Serialize, Deserialize, Default)]
pub struct LooksDto {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pictures: Vec<PicDto>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    paints: Vec<PaintDto>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    stickers: Vec<StickerDto>,
}

impl LooksDto {
    pub fn is_empty(&self) -> bool {
        self.paints.is_empty() && self.stickers.is_empty()
    }
}

/// A PNG or JPEG file as base64 text.
#[derive(Serialize, Deserialize)]
struct PicDto {
    file: String,
    size: [u32; 2],
}

#[derive(Serialize, Deserialize)]
struct PaintDto {
    /// None: the whole body.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    on: Vec<FaceDto>,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    color: Option<[f32; 3]>,
    #[serde(default)]
    metallic: f32,
    roughness: f32,
    #[serde(default)]
    clear: f32,
    #[serde(default)]
    glow: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    cover: Option<CoverDto>,
}

#[derive(Serialize, Deserialize)]
struct CoverDto {
    /// A pattern's name, or the number of a picture.
    what: WhatDto,
    size: f64,
    #[serde(default)]
    turn: f64,
    #[serde(default)]
    depth: f64,
}

#[derive(Serialize, Deserialize)]
#[serde(untagged)]
enum WhatDto {
    Picture(usize),
    Pattern(String),
}

#[derive(Serialize, Deserialize)]
struct StickerDto {
    picture: usize,
    on: FaceDto,
    at: [f64; 3],
    facing: [f64; 3],
    width: f64,
    #[serde(default)]
    turn: f64,
    strength: f32,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    beyond: bool,
}

pub fn looks_to(l: &Looks) -> LooksDto {
    let mut pics: Vec<Pic> = Vec::new();
    let mut number = |p: &Pic| match pics.iter().position(|q| q == p) {
        Some(i) => i,
        None => {
            pics.push(p.clone());
            pics.len() - 1
        }
    };
    let paints = l
        .paints
        .iter()
        .map(|p| {
            let f = &p.finish;
            PaintDto {
                on: p.on.iter().map(face_to).collect(),
                name: p.name.clone(),
                color: f.color,
                metallic: f.metallic,
                roughness: f.roughness,
                clear: f.clear,
                glow: f.glow,
                cover: f.cover.as_ref().map(|c| CoverDto {
                    what: match &c.what {
                        What::Pattern(p) => WhatDto::Pattern(p.name().into()),
                        What::Picture(p) => WhatDto::Picture(number(p)),
                    },
                    size: c.size,
                    turn: c.turn,
                    depth: c.depth,
                }),
            }
        })
        .collect();
    let stickers = l
        .stickers
        .iter()
        .map(|s| StickerDto {
            picture: number(&s.picture),
            on: face_to(&s.on),
            at: s.at,
            facing: s.facing,
            width: s.width,
            turn: s.turn,
            strength: s.strength,
            beyond: s.beyond,
        })
        .collect();
    LooksDto {
        pictures: pics
            .iter()
            .map(|p| PicDto {
                file: crate::mcp::base64(p.bytes()),
                size: p.size(),
            })
            .collect(),
        paints,
        stickers,
    }
}

pub fn looks_from(d: LooksDto) -> Result<Arc<Looks>, String> {
    const SPOILT: &str = "a picture on a body is damaged";
    let pics: Vec<Pic> = d
        .pictures
        .into_iter()
        .map(|p| {
            let bytes = crate::picture::from_base64(&p.file).ok_or(SPOILT)?;
            Ok::<_, String>(Pic::kept(bytes.into(), p.size))
        })
        .collect::<Result<_, _>>()?;
    let pic = |i: usize| pics.get(i).cloned().ok_or(SPOILT.to_string());
    let paints = d
        .paints
        .into_iter()
        .map(|p| {
            let cover = match p.cover {
                None => None,
                Some(c) => {
                    let what = match c.what {
                        WhatDto::Picture(i) => Some(What::Picture(pic(i)?)),
                        // (a pattern of a later version: the surface without it)
                        WhatDto::Pattern(n) => Pattern::named(&n).map(What::Pattern),
                    };
                    what.map(|what| Cover {
                        what,
                        size: c.size,
                        turn: c.turn,
                        depth: c.depth,
                    })
                }
            };
            Ok::<_, String>(Paint {
                on: p.on.into_iter().map(face_from).collect(),
                name: p.name,
                finish: Finish {
                    color: p.color,
                    metallic: p.metallic,
                    roughness: p.roughness,
                    clear: p.clear,
                    glow: p.glow,
                    cover,
                },
            })
        })
        .collect::<Result<_, _>>()?;
    let stickers = d
        .stickers
        .into_iter()
        .map(|s| {
            Ok::<_, String>(Sticker {
                picture: pic(s.picture)?,
                on: face_from(s.on),
                at: s.at,
                facing: s.facing,
                width: s.width,
                turn: s.turn,
                strength: s.strength,
                beyond: s.beyond,
            })
        })
        .collect::<Result<_, _>>()?;
    Ok(Arc::new(Looks { paints, stickers }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::FaceRef;

    #[test]
    fn looks_round_trip_with_each_picture_once() {
        let mut file = std::io::Cursor::new(Vec::new());
        image::RgbImage::from_pixel(30, 20, image::Rgb([9, 90, 200]))
            .write_to(&mut file, image::ImageFormat::Png)
            .unwrap();
        let pic = Pic::new(file.into_inner()).unwrap();
        let on = FaceRef {
            index: 2,
            at: [1.0, 2.0, 3.0],
            name: Some(77),
        };
        let mut l = Looks::default();
        l.paints.push(Paint {
            on: Vec::new(),
            name: "Oak".into(),
            finish: crate::look::Ready::named("oak").unwrap().finish(),
        });
        l.paints.push(Paint {
            on: vec![on],
            name: String::new(),
            finish: Finish {
                color: Some([0.1, 0.2, 0.3]),
                clear: 0.5,
                glow: 1.0,
                cover: Some(Cover {
                    what: What::Picture(pic.clone()),
                    size: 12.0,
                    turn: 30.0,
                    depth: 0.0,
                }),
                ..Finish::default()
            },
        });
        for beyond in [false, true] {
            l.stickers.push(Sticker {
                picture: pic.clone(),
                on,
                at: [4.0, 5.0, 6.0],
                facing: [0.0, 0.0, 1.0],
                width: 8.0,
                turn: -15.0,
                strength: 0.75,
                beyond,
            });
        }
        let json = serde_json::to_string(&looks_to(&l)).unwrap();
        assert_eq!(json.matches("\"file\"").count(), 1);
        let back = looks_from(serde_json::from_str(&json).unwrap()).unwrap();
        assert_eq!(*back, l);
        // a picture that is not there is said; a pattern nobody knows yet is left out
        let none = json.replace("\"picture\":0", "\"picture\":3");
        assert!(looks_from(serde_json::from_str(&none).unwrap()).is_err());
        let later = json.replace("\"wood\"", "\"marble\"");
        let back = looks_from(serde_json::from_str(&later).unwrap()).unwrap();
        assert_eq!(back.paints[0].finish.cover, None);
    }
}
