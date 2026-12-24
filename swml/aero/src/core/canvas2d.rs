//! A small 2D drawing list for overlays drawn inside the game's own frame: pixel-space triangles
//! (top-left origin, y down), batched by texture, plus a built-in bitmap font. Building the list
//! is plain Rust (tested on the host); `flush` draws it with OpenGL 3.3 on the game's render
//! thread. Not imgui: a second `imgui::Context` next to the overlay's would panic.

/// One vertex: pixel position, texture coordinate, straight-alpha RGBA colour.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Vertex {
    pub pos: [f32; 2],
    pub uv: [f32; 2],
    pub col: [f32; 4],
}

/// A run of vertices drawn with one texture (0 = the built-in atlas).
#[derive(Clone, Copy, Debug, PartialEq)]
struct Batch {
    tex: u32,
    first: usize,
    count: usize,
}

const GLYPH_W: usize = 7;
const GLYPH_H: usize = 13;
/// Atlas slots are 8x16; slot 0 holds the white block, glyph `i` slot `i + 1`.
const SLOT_W: usize = 8;
const SLOT_H: usize = 16;
const SLOTS_PER_ROW: usize = ATLAS_W / SLOT_W;
const ATLAS_W: usize = 128;
const ATLAS_H: usize = 128;
/// Texel centre inside the white block: untextured primitives sample it.
const WHITE_UV: [f32; 2] = [0.5 / ATLAS_W as f32, 0.5 / ATLAS_H as f32];

/// Extra glyphs after ASCII `0x20..=0x7E`, in `FONT` order.
const EXTRA: [char; 5] = ['°', '−', '·', '²', '×'];

/// 7x13 glyphs, one byte per row top first, bit 7 = leftmost column; baseline under row 9.
/// ASCII `0x20..=0x7E`, then `EXTRA`.
#[rustfmt::skip]
const FONT: [[u8; GLYPH_H]; 95 + EXTRA.len()] = [
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // space
    [0x00, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00], // !
    [0x00, 0x28, 0x28, 0x28, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // "
    [0x00, 0x00, 0x14, 0x24, 0x7E, 0x28, 0x28, 0xFC, 0x48, 0x50, 0x00, 0x00, 0x00], // #
    [0x00, 0x10, 0x38, 0x54, 0x50, 0x70, 0x1C, 0x14, 0x54, 0x38, 0x10, 0x10, 0x00], // $
    [0x00, 0x60, 0x90, 0x90, 0x64, 0x18, 0x6C, 0x12, 0x12, 0x0C, 0x00, 0x00, 0x00], // %
    [0x00, 0x1C, 0x20, 0x20, 0x30, 0x30, 0x4A, 0x4E, 0x64, 0x3A, 0x00, 0x00, 0x00], // &
    [0x00, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // '
    [0x0C, 0x08, 0x08, 0x10, 0x10, 0x10, 0x10, 0x10, 0x08, 0x08, 0x0C, 0x00, 0x00], // (
    [0x30, 0x10, 0x10, 0x08, 0x08, 0x08, 0x08, 0x08, 0x10, 0x10, 0x30, 0x00, 0x00], // )
    [0x00, 0x10, 0x54, 0x38, 0x38, 0x54, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // *
    [0x00, 0x00, 0x00, 0x10, 0x10, 0x10, 0xFE, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00], // +
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x10, 0x20, 0x00, 0x00], // ,
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x38, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // -
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00], // .
    [0x00, 0x02, 0x04, 0x04, 0x08, 0x08, 0x10, 0x10, 0x20, 0x20, 0x40, 0x00, 0x00], // /
    [0x00, 0x3C, 0x24, 0x42, 0x42, 0x4A, 0x42, 0x42, 0x24, 0x3C, 0x00, 0x00, 0x00], // 0
    [0x00, 0x70, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x7C, 0x00, 0x00, 0x00], // 1
    [0x00, 0x3C, 0x42, 0x02, 0x02, 0x04, 0x08, 0x10, 0x20, 0x7E, 0x00, 0x00, 0x00], // 2
    [0x00, 0x3C, 0x42, 0x02, 0x02, 0x1C, 0x02, 0x02, 0x42, 0x3C, 0x00, 0x00, 0x00], // 3
    [0x00, 0x0C, 0x0C, 0x14, 0x34, 0x24, 0x44, 0x7E, 0x04, 0x04, 0x00, 0x00, 0x00], // 4
    [0x00, 0x7C, 0x40, 0x40, 0x7C, 0x06, 0x02, 0x02, 0x46, 0x3C, 0x00, 0x00, 0x00], // 5
    [0x00, 0x1C, 0x22, 0x40, 0x5C, 0x66, 0x42, 0x42, 0x26, 0x3C, 0x00, 0x00, 0x00], // 6
    [0x00, 0x7E, 0x06, 0x04, 0x04, 0x08, 0x08, 0x10, 0x10, 0x20, 0x00, 0x00, 0x00], // 7
    [0x00, 0x3C, 0x42, 0x42, 0x42, 0x3C, 0x42, 0x42, 0x42, 0x3C, 0x00, 0x00, 0x00], // 8
    [0x00, 0x3C, 0x64, 0x42, 0x42, 0x46, 0x3A, 0x02, 0x44, 0x38, 0x00, 0x00, 0x00], // 9
    [0x00, 0x00, 0x00, 0x00, 0x10, 0x10, 0x00, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00], // :
    [0x00, 0x00, 0x00, 0x00, 0x10, 0x10, 0x00, 0x00, 0x10, 0x10, 0x20, 0x00, 0x00], // ;
    [0x00, 0x00, 0x00, 0x02, 0x1C, 0x60, 0x60, 0x1C, 0x02, 0x00, 0x00, 0x00, 0x00], // <
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x7E, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00, 0x00], // =
    [0x00, 0x00, 0x00, 0x40, 0x38, 0x06, 0x06, 0x38, 0x40, 0x00, 0x00, 0x00, 0x00], // >
    [0x00, 0x1C, 0x22, 0x02, 0x0C, 0x18, 0x10, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00], // ?
    [0x00, 0x00, 0x1C, 0x26, 0x42, 0x4E, 0x52, 0x52, 0x4E, 0x60, 0x20, 0x1C, 0x00], // @
    [0x00, 0x18, 0x18, 0x18, 0x24, 0x24, 0x24, 0x3C, 0x42, 0x42, 0x00, 0x00, 0x00], // A
    [0x00, 0x7C, 0x42, 0x42, 0x42, 0x7C, 0x42, 0x42, 0x42, 0x7C, 0x00, 0x00, 0x00], // B
    [0x00, 0x1C, 0x22, 0x40, 0x40, 0x40, 0x40, 0x40, 0x22, 0x1C, 0x00, 0x00, 0x00], // C
    [0x00, 0x78, 0x44, 0x42, 0x42, 0x42, 0x42, 0x42, 0x44, 0x78, 0x00, 0x00, 0x00], // D
    [0x00, 0x7E, 0x40, 0x40, 0x40, 0x7E, 0x40, 0x40, 0x40, 0x7E, 0x00, 0x00, 0x00], // E
    [0x00, 0x7E, 0x40, 0x40, 0x40, 0x7E, 0x40, 0x40, 0x40, 0x40, 0x00, 0x00, 0x00], // F
    [0x00, 0x1C, 0x22, 0x40, 0x40, 0x46, 0x42, 0x42, 0x22, 0x1C, 0x00, 0x00, 0x00], // G
    [0x00, 0x42, 0x42, 0x42, 0x42, 0x7E, 0x42, 0x42, 0x42, 0x42, 0x00, 0x00, 0x00], // H
    [0x00, 0x7C, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x7C, 0x00, 0x00, 0x00], // I
    [0x00, 0x1C, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x44, 0x38, 0x00, 0x00, 0x00], // J
    [0x00, 0x42, 0x44, 0x48, 0x50, 0x70, 0x48, 0x4C, 0x44, 0x42, 0x00, 0x00, 0x00], // K
    [0x00, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x7E, 0x00, 0x00, 0x00], // L
    [0x00, 0x42, 0x66, 0x66, 0x5A, 0x5A, 0x5A, 0x42, 0x42, 0x42, 0x00, 0x00, 0x00], // M
    [0x00, 0x62, 0x62, 0x52, 0x52, 0x5A, 0x4A, 0x4A, 0x46, 0x46, 0x00, 0x00, 0x00], // N
    [0x00, 0x3C, 0x24, 0x42, 0x42, 0x42, 0x42, 0x42, 0x24, 0x3C, 0x00, 0x00, 0x00], // O
    [0x00, 0x7C, 0x42, 0x42, 0x42, 0x7C, 0x40, 0x40, 0x40, 0x40, 0x00, 0x00, 0x00], // P
    [0x00, 0x3C, 0x24, 0x42, 0x42, 0x42, 0x42, 0x42, 0x26, 0x3C, 0x04, 0x04, 0x00], // Q
    [0x00, 0xF8, 0x84, 0x84, 0x84, 0xF8, 0x88, 0x84, 0x84, 0x82, 0x00, 0x00, 0x00], // R
    [0x00, 0x3C, 0x42, 0x40, 0x60, 0x3C, 0x02, 0x02, 0x42, 0x3C, 0x00, 0x00, 0x00], // S
    [0x00, 0xFE, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00], // T
    [0x00, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x3C, 0x00, 0x00, 0x00], // U
    [0x00, 0x42, 0x42, 0x24, 0x24, 0x24, 0x24, 0x18, 0x18, 0x18, 0x00, 0x00, 0x00], // V
    [0x00, 0x82, 0x92, 0x92, 0xAA, 0xAA, 0xAA, 0x6C, 0x44, 0x44, 0x00, 0x00, 0x00], // W
    [0x00, 0x42, 0x24, 0x24, 0x18, 0x18, 0x18, 0x24, 0x24, 0x42, 0x00, 0x00, 0x00], // X
    [0x00, 0x82, 0x44, 0x28, 0x28, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00], // Y
    [0x00, 0x7E, 0x06, 0x04, 0x08, 0x18, 0x10, 0x20, 0x60, 0x7E, 0x00, 0x00, 0x00], // Z
    [0x18, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x18, 0x00, 0x00], // [
    [0x00, 0x40, 0x20, 0x20, 0x10, 0x10, 0x08, 0x08, 0x04, 0x04, 0x02, 0x00, 0x00], // \
    [0x30, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x30, 0x00, 0x00], // ]
    [0x00, 0x30, 0x48, 0x84, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // ^
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFE], // _
    [0x10, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // `
    [0x00, 0x00, 0x00, 0x38, 0x44, 0x04, 0x3C, 0x44, 0x44, 0x3C, 0x00, 0x00, 0x00], // a
    [0x40, 0x40, 0x40, 0x78, 0x44, 0x44, 0x44, 0x44, 0x44, 0x78, 0x00, 0x00, 0x00], // b
    [0x00, 0x00, 0x00, 0x38, 0x64, 0x40, 0x40, 0x40, 0x60, 0x3C, 0x00, 0x00, 0x00], // c
    [0x04, 0x04, 0x04, 0x3C, 0x44, 0x44, 0x44, 0x44, 0x44, 0x3C, 0x00, 0x00, 0x00], // d
    [0x00, 0x00, 0x00, 0x38, 0x64, 0x44, 0x7C, 0x40, 0x44, 0x38, 0x00, 0x00, 0x00], // e
    [0x0C, 0x10, 0x10, 0x7C, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00], // f
    [0x00, 0x00, 0x00, 0x3C, 0x44, 0x44, 0x44, 0x44, 0x44, 0x3C, 0x04, 0x24, 0x18], // g
    [0x40, 0x40, 0x40, 0x58, 0x64, 0x44, 0x44, 0x44, 0x44, 0x44, 0x00, 0x00, 0x00], // h
    [0x10, 0x00, 0x00, 0x70, 0x10, 0x10, 0x10, 0x10, 0x10, 0x7C, 0x00, 0x00, 0x00], // i
    [0x08, 0x00, 0x00, 0x38, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x30], // j
    [0x40, 0x40, 0x40, 0x44, 0x48, 0x50, 0x60, 0x50, 0x48, 0x44, 0x00, 0x00, 0x00], // k
    [0x70, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x0C, 0x00, 0x00, 0x00], // l
    [0x00, 0x00, 0x00, 0x7C, 0x54, 0x54, 0x54, 0x54, 0x54, 0x54, 0x00, 0x00, 0x00], // m
    [0x00, 0x00, 0x00, 0x58, 0x64, 0x44, 0x44, 0x44, 0x44, 0x44, 0x00, 0x00, 0x00], // n
    [0x00, 0x00, 0x00, 0x38, 0x44, 0x44, 0x44, 0x44, 0x44, 0x38, 0x00, 0x00, 0x00], // o
    [0x00, 0x00, 0x00, 0x78, 0x44, 0x44, 0x44, 0x44, 0x44, 0x78, 0x40, 0x40, 0x40], // p
    [0x00, 0x00, 0x00, 0x3C, 0x44, 0x44, 0x44, 0x44, 0x44, 0x3C, 0x04, 0x04, 0x04], // q
    [0x00, 0x00, 0x00, 0x3C, 0x32, 0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00], // r
    [0x00, 0x00, 0x00, 0x38, 0x44, 0x40, 0x38, 0x04, 0x44, 0x38, 0x00, 0x00, 0x00], // s
    [0x00, 0x10, 0x10, 0x7C, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1C, 0x00, 0x00, 0x00], // t
    [0x00, 0x00, 0x00, 0x44, 0x44, 0x44, 0x44, 0x44, 0x44, 0x3C, 0x00, 0x00, 0x00], // u
    [0x00, 0x00, 0x00, 0x44, 0x44, 0x28, 0x28, 0x28, 0x10, 0x10, 0x00, 0x00, 0x00], // v
    [0x00, 0x00, 0x00, 0x82, 0x82, 0x54, 0x54, 0x6C, 0x28, 0x28, 0x00, 0x00, 0x00], // w
    [0x00, 0x00, 0x00, 0x44, 0x28, 0x28, 0x10, 0x28, 0x28, 0x44, 0x00, 0x00, 0x00], // x
    [0x00, 0x00, 0x00, 0x44, 0x44, 0x28, 0x28, 0x28, 0x30, 0x10, 0x10, 0x20, 0x60], // y
    [0x00, 0x00, 0x00, 0x7C, 0x04, 0x08, 0x10, 0x20, 0x40, 0x7C, 0x00, 0x00, 0x00], // z
    [0x1C, 0x10, 0x10, 0x10, 0x10, 0x60, 0x10, 0x10, 0x10, 0x10, 0x1C, 0x00, 0x00], // {
    [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00], // |
    [0x70, 0x10, 0x10, 0x10, 0x10, 0x0C, 0x10, 0x10, 0x10, 0x10, 0x70, 0x00, 0x00], // }
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x70, 0x0E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // ~
    [0x00, 0x18, 0x24, 0x24, 0x18, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // °
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // −
    [0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // ·
    [0x00, 0x38, 0x08, 0x18, 0x10, 0x38, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], // ²
    [0x00, 0x00, 0x00, 0x44, 0x28, 0x10, 0x28, 0x44, 0x00, 0x00, 0x00, 0x00, 0x00], // ×
];

fn glyph_index(c: char) -> usize {
    match c {
        ' '..='~' => c as usize - 0x20,
        _ => EXTRA.iter().position(|&e| e == c).map_or('?' as usize - 0x20, |i| 95 + i),
    }
}

/// Top-left texel of glyph `i` in the atlas.
fn glyph_origin(i: usize) -> (usize, usize) {
    let slot = i + 1;
    ((slot % SLOTS_PER_ROW) * SLOT_W, (slot / SLOTS_PER_ROW) * SLOT_H)
}

/// The atlas as RGBA8 rows, top row first: a 2x2 white block at (0, 0) and the glyphs in white
/// with coverage in alpha.
#[cfg_attr(not(windows), allow(dead_code))]
fn atlas_rgba() -> Vec<u8> {
    let mut px = vec![0u8; ATLAS_W * ATLAS_H * 4];
    let mut set = |x: usize, y: usize| px[(y * ATLAS_W + x) * 4..][..4].copy_from_slice(&[255; 4]);
    for (x, y) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
        set(x, y);
    }
    for (i, rows) in FONT.iter().enumerate() {
        let (ox, oy) = glyph_origin(i);
        for (y, &bits) in rows.iter().enumerate() {
            for x in (0..GLYPH_W).filter(|x| bits & (0x80 >> x) != 0) {
                set(ox + x, oy + y);
            }
        }
    }
    px
}

fn sub(a: [f32; 2], b: [f32; 2]) -> [f32; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

/// `v` scaled to length 1 (zero for a near-zero `v`).
fn normalize(v: [f32; 2]) -> [f32; 2] {
    let len = v[0].hypot(v[1]);
    if len < 1e-6 {
        [0.0, 0.0]
    } else {
        [v[0] / len, v[1] / len]
    }
}

/// Unit normal of the edge a -> b (zero for a point).
fn edge_normal(a: [f32; 2], b: [f32; 2]) -> [f32; 2] {
    let d = sub(b, a);
    normalize([-d[1], d[0]])
}

/// Points of a circle, clockwise on screen.
fn circle_points(c: [f32; 2], r: f32) -> Vec<[f32; 2]> {
    let n = (r.max(1.0).sqrt() * 6.0).clamp(12.0, 96.0) as usize;
    (0..n).map(|i| {
        let a = i as f32 / n as f32 * std::f32::consts::TAU;
        [c[0] + r * a.cos(), c[1] + r * a.sin()]
    })
    .collect()
}

/// Outline of a rectangle with corners rounded by `r`, clockwise on screen.
fn rounded_points(a: [f32; 2], b: [f32; 2], r: f32) -> Vec<[f32; 2]> {
    let (x0, x1, y0, y1) = (a[0].min(b[0]), a[0].max(b[0]), a[1].min(b[1]), a[1].max(b[1]));
    let r = r.min((x1 - x0) * 0.5).min((y1 - y0) * 0.5);
    if r.is_nan() || r < 0.5 {
        return vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
    }
    let segs = (r * 0.5).clamp(3.0, 12.0) as usize;
    let corners = [([x0 + r, y0 + r], 2.0), ([x1 - r, y0 + r], 3.0), ([x1 - r, y1 - r], 0.0), ([x0 + r, y1 - r], 1.0)];
    let mut pts = Vec::with_capacity(4 * (segs + 1));
    for (c, quarter) in corners {
        for s in 0..=segs {
            let ang = (quarter + s as f32 / segs as f32) * std::f32::consts::FRAC_PI_2;
            pts.push([c[0] + r * ang.cos(), c[1] + r * ang.sin()]);
        }
    }
    pts
}

/// A frame's 2D draw list.
#[derive(Default)]
pub struct Canvas {
    verts: Vec<Vertex>,
    batches: Vec<Batch>,
}

impl Canvas {
    pub fn new() -> Canvas {
        Canvas::default()
    }

    pub fn clear(&mut self) {
        self.verts.clear();
        self.batches.clear();
    }

    pub fn is_empty(&self) -> bool {
        self.verts.is_empty()
    }

    fn push(&mut self, tex: u32, v: &[Vertex]) {
        match self.batches.last_mut() {
            Some(b) if b.tex == tex => b.count += v.len(),
            _ => self.batches.push(Batch { tex, first: self.verts.len(), count: v.len() }),
        }
        self.verts.extend_from_slice(v);
    }

    fn tri(&mut self, a: [f32; 2], b: [f32; 2], c: [f32; 2], col: [f32; 4]) {
        let v = |pos| Vertex { pos, uv: WHITE_UV, col };
        self.push(0, &[v(a), v(b), v(c)]);
    }

    /// Quad corners and texture coordinates in order around it.
    fn quad(&mut self, tex: u32, p: [[f32; 2]; 4], uv: [[f32; 2]; 4], col: [f32; 4]) {
        let v = |i: usize| Vertex { pos: p[i], uv: uv[i], col };
        self.push(tex, &[v(0), v(1), v(2), v(0), v(2), v(3)]);
    }

    fn solid_quad(&mut self, p: [[f32; 2]; 4], col: [f32; 4]) {
        self.quad(0, p, [WHITE_UV; 4], col);
    }

    pub fn line(&mut self, a: [f32; 2], b: [f32; 2], col: [f32; 4], thick: f32) {
        let n = edge_normal(a, b);
        let h = thick * 0.5;
        if n == [0.0, 0.0] || h.is_nan() || h <= 0.0 {
            return;
        }
        let o = [n[0] * h, n[1] * h];
        self.solid_quad([[a[0] + o[0], a[1] + o[1]], [b[0] + o[0], b[1] + o[1]], [b[0] - o[0], b[1] - o[1]], [a[0] - o[0], a[1] - o[1]]], col);
    }

    pub fn rect_filled(&mut self, a: [f32; 2], b: [f32; 2], col: [f32; 4]) {
        self.solid_quad([a, [b[0], a[1]], b, [a[0], b[1]]], col);
    }

    pub fn rect_stroke(&mut self, a: [f32; 2], b: [f32; 2], col: [f32; 4], thick: f32) {
        self.closed_stroke(&[a, [b[0], a[1]], b, [a[0], b[1]]], col, thick);
    }

    pub fn rounded_rect_filled(&mut self, a: [f32; 2], b: [f32; 2], r: f32, col: [f32; 4]) {
        self.convex_poly_filled(&rounded_points(a, b, r), col);
    }

    pub fn rounded_rect_stroke(&mut self, a: [f32; 2], b: [f32; 2], r: f32, col: [f32; 4], thick: f32) {
        self.closed_stroke(&rounded_points(a, b, r), col, thick);
    }

    pub fn triangle_filled(&mut self, a: [f32; 2], b: [f32; 2], c: [f32; 2], col: [f32; 4]) {
        self.tri(a, b, c, col);
    }

    pub fn triangle_stroke(&mut self, a: [f32; 2], b: [f32; 2], c: [f32; 2], col: [f32; 4], thick: f32) {
        self.closed_stroke(&[a, b, c], col, thick);
    }

    pub fn circle_filled(&mut self, center: [f32; 2], r: f32, col: [f32; 4]) {
        if r > 0.0 {
            self.convex_poly_filled(&circle_points(center, r), col);
        }
    }

    pub fn circle_stroke(&mut self, center: [f32; 2], r: f32, col: [f32; 4], thick: f32) {
        if r > 0.0 {
            self.closed_stroke(&circle_points(center, r), col, thick);
        }
    }

    /// A convex polygon, as a fan from its first point.
    pub fn convex_poly_filled(&mut self, pts: &[[f32; 2]], col: [f32; 4]) {
        for i in 1..pts.len().saturating_sub(1) {
            self.tri(pts[0], pts[i], pts[i + 1], col);
        }
    }

    /// Outline of a convex polygon, `thick` centred on its edges, mitred corners.
    fn closed_stroke(&mut self, pts: &[[f32; 2]], col: [f32; 4], thick: f32) {
        let mut p: Vec<[f32; 2]> = Vec::with_capacity(pts.len());
        for &q in pts {
            if p.last().is_none_or(|&l| edge_normal(l, q) != [0.0, 0.0]) {
                p.push(q);
            }
        }
        while p.len() > 2 && edge_normal(p[p.len() - 1], p[0]) == [0.0, 0.0] {
            p.pop();
        }
        let (n, h) = (p.len(), thick * 0.5);
        if n < 2 || h.is_nan() || h <= 0.0 {
            return;
        }
        let normals: Vec<[f32; 2]> = (0..n).map(|i| edge_normal(p[i], p[(i + 1) % n])).collect();
        let offs: Vec<[f32; 2]> = (0..n)
            .map(|i| {
                let (a, b) = (normals[(i + n - 1) % n], normals[i]);
                let m = normalize([a[0] + b[0], a[1] + b[1]]);
                let m = if m == [0.0, 0.0] { b } else { m };
                // Miter length, capped at 4x for sharp corners.
                let s = h / (m[0] * b[0] + m[1] * b[1]).max(0.25);
                [m[0] * s, m[1] * s]
            })
            .collect();
        for i in 0..n {
            let j = (i + 1) % n;
            let (a, b, oa, ob) = (p[i], p[j], offs[i], offs[j]);
            self.solid_quad([[a[0] + oa[0], a[1] + oa[1]], [b[0] + ob[0], b[1] + ob[1]], [b[0] - ob[0], b[1] - ob[1]], [a[0] - oa[0], a[1] - oa[1]]], col);
        }
    }

    /// A textured quad from an external GL texture (non-zero), `a` top-left, `b` bottom-right.
    pub fn image(&mut self, gl_tex: u32, uv_tl: [f32; 2], uv_br: [f32; 2], a: [f32; 2], b: [f32; 2], tint: [f32; 4]) {
        self.quad(gl_tex, [a, [b[0], a[1]], b, [a[0], b[1]]], [uv_tl, [uv_br[0], uv_tl[1]], uv_br, [uv_tl[0], uv_br[1]]], tint);
    }

    /// Text with its top-left at `pos` (snapped to whole pixels); `\n` starts a new line.
    pub fn text(&mut self, pos: [f32; 2], col: [f32; 4], s: &str) {
        let (x0, mut y) = (pos[0].round(), pos[1].round());
        let mut x = x0;
        let (gw, gh) = (GLYPH_W as f32, GLYPH_H as f32);
        for c in s.chars() {
            if c == '\n' {
                x = x0;
                y += gh;
                continue;
            }
            let i = glyph_index(c);
            if FONT[i].iter().any(|&r| r != 0) {
                let (ox, oy) = glyph_origin(i);
                let (u0, v0) = (ox as f32 / ATLAS_W as f32, oy as f32 / ATLAS_H as f32);
                let (u1, v1) = ((ox + GLYPH_W) as f32 / ATLAS_W as f32, (oy + GLYPH_H) as f32 / ATLAS_H as f32);
                self.quad(0, [[x, y], [x + gw, y], [x + gw, y + gh], [x, y + gh]], [[u0, v0], [u1, v0], [u1, v1], [u0, v1]], col);
            }
            x += gw;
        }
    }

    /// Width (longest line) and height of `s` drawn by `text`.
    pub fn measure_text(&self, s: &str) -> [f32; 2] {
        let (w, lines) = s.split('\n').fold((0, 0), |(w, n), l| (w.max(l.chars().count()), n + 1));
        [(w * GLYPH_W) as f32, (lines * GLYPH_H) as f32]
    }

    pub fn line_height(&self) -> f32 {
        GLYPH_H as f32
    }
}

// ---------------------------------------------------------------------------------------------
// OpenGL (render thread, the game's context current)
// ---------------------------------------------------------------------------------------------

#[cfg(windows)]
mod gl {
    use std::ffi::c_void;
    use std::sync::OnceLock;

    use crate::core::logging::log_line;
    use crate::core::paint::gl_proc;

    pub const TRIANGLES: u32 = 0x0004;
    pub const CULL_FACE: u32 = 0x0B44;
    pub const DEPTH_TEST: u32 = 0x0B71;
    pub const DEPTH_WRITEMASK: u32 = 0x0B72;
    pub const BLEND: u32 = 0x0BE2;
    pub const SCISSOR_TEST: u32 = 0x0C11;
    pub const SRC_ALPHA: u32 = 0x0302;
    pub const ONE_MINUS_SRC_ALPHA: u32 = 0x0303;
    pub const BLEND_DST_RGB: u32 = 0x80C8;
    pub const BLEND_SRC_RGB: u32 = 0x80C9;
    pub const BLEND_DST_ALPHA: u32 = 0x80CA;
    pub const BLEND_SRC_ALPHA: u32 = 0x80CB;
    pub const TEXTURE_2D: u32 = 0x0DE1;
    pub const TEXTURE_BINDING_2D: u32 = 0x8069;
    pub const TEXTURE0: u32 = 0x84C0;
    pub const ACTIVE_TEXTURE: u32 = 0x84E0;
    pub const VERTEX_ARRAY_BINDING: u32 = 0x85B5;
    pub const ARRAY_BUFFER: u32 = 0x8892;
    pub const ARRAY_BUFFER_BINDING: u32 = 0x8894;
    pub const STREAM_DRAW: u32 = 0x88E0;
    pub const CURRENT_PROGRAM: u32 = 0x8B8D;
    pub const SAMPLER_BINDING: u32 = 0x8919;
    pub const DRAW_FRAMEBUFFER_BINDING: u32 = 0x8CA6;
    const FLOAT: u32 = 0x1406;
    const UNSIGNED_BYTE: u32 = 0x1401;
    const RGBA: u32 = 0x1908;
    const RGBA8: u32 = 0x8058;
    const NEAREST: i32 = 0x2600;
    const CLAMP_TO_EDGE: i32 = 0x812F;
    const TEXTURE_MAG_FILTER: u32 = 0x2800;
    const TEXTURE_MIN_FILTER: u32 = 0x2801;
    const TEXTURE_WRAP_S: u32 = 0x2802;
    const TEXTURE_WRAP_T: u32 = 0x2803;
    const UNPACK_ROW_LENGTH: u32 = 0x0CF2;
    const UNPACK_SKIP_ROWS: u32 = 0x0CF3;
    const UNPACK_SKIP_PIXELS: u32 = 0x0CF4;
    const PIXEL_UNPACK_BUFFER: u32 = 0x88EC;
    const PIXEL_UNPACK_BUFFER_BINDING: u32 = 0x88EF;
    const FRAGMENT_SHADER: u32 = 0x8B30;
    const VERTEX_SHADER: u32 = 0x8B31;
    const COMPILE_STATUS: u32 = 0x8B81;
    const LINK_STATUS: u32 = 0x8B82;

    const VS: &std::ffi::CStr = c"#version 330 core
layout(location = 0) in vec2 a_pos;
layout(location = 1) in vec2 a_uv;
layout(location = 2) in vec4 a_col;
uniform vec2 u_screen;
out vec2 v_uv;
out vec4 v_col;
void main() {
    v_uv = a_uv;
    v_col = a_col;
    gl_Position = vec4(a_pos.x / u_screen.x * 2.0 - 1.0, 1.0 - a_pos.y / u_screen.y * 2.0, 0.0, 1.0);
}
";
    const FS: &std::ffi::CStr = c"#version 330 core
in vec2 v_uv;
in vec4 v_col;
uniform sampler2D u_tex;
out vec4 o_col;
void main() {
    o_col = texture(u_tex, v_uv) * v_col;
}
";

    /// The entry points used every flush.
    pub struct Fns {
        pub get_integerv: unsafe extern "system" fn(u32, *mut i32),
        pub get_booleanv: unsafe extern "system" fn(u32, *mut u8),
        pub is_enabled: unsafe extern "system" fn(u32) -> u8,
        pub enable: unsafe extern "system" fn(u32),
        pub disable: unsafe extern "system" fn(u32),
        pub blend_func: unsafe extern "system" fn(u32, u32),
        pub blend_func_separate: unsafe extern "system" fn(u32, u32, u32, u32),
        pub depth_mask: unsafe extern "system" fn(u8),
        pub use_program: unsafe extern "system" fn(u32),
        pub bind_vertex_array: unsafe extern "system" fn(u32),
        pub bind_buffer: unsafe extern "system" fn(u32, u32),
        pub buffer_data: unsafe extern "system" fn(u32, isize, *const c_void, u32),
        pub active_texture: unsafe extern "system" fn(u32),
        pub bind_texture: unsafe extern "system" fn(u32, u32),
        pub bind_sampler: unsafe extern "system" fn(u32, u32),
        pub uniform2f: unsafe extern "system" fn(i32, f32, f32),
        pub draw_arrays: unsafe extern "system" fn(u32, i32, i32),
    }

    pub fn fns() -> Option<&'static Fns> {
        static F: OnceLock<Option<Fns>> = OnceLock::new();
        F.get_or_init(|| unsafe {
            let f = |name: &std::ffi::CStr| {
                let p = gl_proc(name);
                if p.is_none() {
                    log_line(&format!("canvas2d: {name:?} missing; no 2D overlay"));
                }
                p
            };
            Some(Fns {
                get_integerv: std::mem::transmute::<usize, _>(f(c"glGetIntegerv")?),
                get_booleanv: std::mem::transmute::<usize, _>(f(c"glGetBooleanv")?),
                is_enabled: std::mem::transmute::<usize, _>(f(c"glIsEnabled")?),
                enable: std::mem::transmute::<usize, _>(f(c"glEnable")?),
                disable: std::mem::transmute::<usize, _>(f(c"glDisable")?),
                blend_func: std::mem::transmute::<usize, _>(f(c"glBlendFunc")?),
                blend_func_separate: std::mem::transmute::<usize, _>(f(c"glBlendFuncSeparate")?),
                depth_mask: std::mem::transmute::<usize, _>(f(c"glDepthMask")?),
                use_program: std::mem::transmute::<usize, _>(f(c"glUseProgram")?),
                bind_vertex_array: std::mem::transmute::<usize, _>(f(c"glBindVertexArray")?),
                bind_buffer: std::mem::transmute::<usize, _>(f(c"glBindBuffer")?),
                buffer_data: std::mem::transmute::<usize, _>(f(c"glBufferData")?),
                active_texture: std::mem::transmute::<usize, _>(f(c"glActiveTexture")?),
                bind_texture: std::mem::transmute::<usize, _>(f(c"glBindTexture")?),
                bind_sampler: std::mem::transmute::<usize, _>(f(c"glBindSampler")?),
                uniform2f: std::mem::transmute::<usize, _>(f(c"glUniform2f")?),
                draw_arrays: std::mem::transmute::<usize, _>(f(c"glDrawArrays")?),
            })
        })
        .as_ref()
    }

    /// The program, vertex array, vertex buffer and font atlas, made once.
    pub struct Res {
        pub program: u32,
        pub vao: u32,
        pub vbo: u32,
        pub atlas: u32,
        pub loc_screen: i32,
    }

    /// Made on first use, with texture unit 0 active and every binding it changes saved by the caller.
    pub unsafe fn res(g: &Fns) -> Option<&'static Res> {
        static R: OnceLock<Option<Res>> = OnceLock::new();
        R.get_or_init(|| {
            let r = make(g);
            if let Err(e) = &r {
                log_line(&format!("canvas2d: {e}; no 2D overlay"));
            }
            r.ok()
        })
        .as_ref()
    }

    unsafe fn make(g: &Fns) -> Result<Res, String> {
        let f = |name: &std::ffi::CStr| gl_proc(name).ok_or_else(|| format!("{name:?} missing"));
        let create_shader: unsafe extern "system" fn(u32) -> u32 = std::mem::transmute(f(c"glCreateShader")?);
        let shader_source: unsafe extern "system" fn(u32, i32, *const *const u8, *const i32) = std::mem::transmute(f(c"glShaderSource")?);
        let compile_shader: unsafe extern "system" fn(u32) = std::mem::transmute(f(c"glCompileShader")?);
        let get_shaderiv: unsafe extern "system" fn(u32, u32, *mut i32) = std::mem::transmute(f(c"glGetShaderiv")?);
        let delete_shader: unsafe extern "system" fn(u32) = std::mem::transmute(f(c"glDeleteShader")?);
        let delete_program: unsafe extern "system" fn(u32) = std::mem::transmute(f(c"glDeleteProgram")?);
        let create_program: unsafe extern "system" fn() -> u32 = std::mem::transmute(f(c"glCreateProgram")?);
        let attach_shader: unsafe extern "system" fn(u32, u32) = std::mem::transmute(f(c"glAttachShader")?);
        let link_program: unsafe extern "system" fn(u32) = std::mem::transmute(f(c"glLinkProgram")?);
        let get_programiv: unsafe extern "system" fn(u32, u32, *mut i32) = std::mem::transmute(f(c"glGetProgramiv")?);
        let get_uniform_location: unsafe extern "system" fn(u32, *const u8) -> i32 = std::mem::transmute(f(c"glGetUniformLocation")?);
        let uniform1i: unsafe extern "system" fn(i32, i32) = std::mem::transmute(f(c"glUniform1i")?);
        let gen_vertex_arrays: unsafe extern "system" fn(i32, *mut u32) = std::mem::transmute(f(c"glGenVertexArrays")?);
        let gen_buffers: unsafe extern "system" fn(i32, *mut u32) = std::mem::transmute(f(c"glGenBuffers")?);
        let vertex_attrib_pointer: unsafe extern "system" fn(u32, i32, u32, u8, i32, *const c_void) = std::mem::transmute(f(c"glVertexAttribPointer")?);
        let enable_vertex_attrib_array: unsafe extern "system" fn(u32) = std::mem::transmute(f(c"glEnableVertexAttribArray")?);
        let gen_textures: unsafe extern "system" fn(i32, *mut u32) = std::mem::transmute(f(c"glGenTextures")?);
        let tex_image_2d: unsafe extern "system" fn(u32, i32, i32, i32, i32, i32, u32, u32, *const c_void) = std::mem::transmute(f(c"glTexImage2D")?);
        let tex_parameteri: unsafe extern "system" fn(u32, u32, i32) = std::mem::transmute(f(c"glTexParameteri")?);
        let pixel_storei: unsafe extern "system" fn(u32, i32) = std::mem::transmute(f(c"glPixelStorei")?);

        let shader = |kind: u32, src: &std::ffi::CStr| -> Result<u32, String> {
            let s = create_shader(kind);
            shader_source(s, 1, &src.as_ptr().cast(), std::ptr::null());
            compile_shader(s);
            let mut ok = 0;
            get_shaderiv(s, COMPILE_STATUS, &mut ok);
            if ok == 0 {
                delete_shader(s);
                return Err(format!("shader {kind:#x} did not compile"));
            }
            Ok(s)
        };
        let (vs, fs) = (shader(VERTEX_SHADER, VS)?, shader(FRAGMENT_SHADER, FS)?);
        let program = create_program();
        attach_shader(program, vs);
        attach_shader(program, fs);
        link_program(program);
        delete_shader(vs);
        delete_shader(fs);
        let mut ok = 0;
        get_programiv(program, LINK_STATUS, &mut ok);
        if ok == 0 {
            delete_program(program);
            return Err("program did not link".into());
        }
        (g.use_program)(program);
        uniform1i(get_uniform_location(program, c"u_tex".as_ptr().cast()), 0);
        let loc_screen = get_uniform_location(program, c"u_screen".as_ptr().cast());

        let (mut vao, mut vbo) = (0, 0);
        gen_vertex_arrays(1, &mut vao);
        gen_buffers(1, &mut vbo);
        (g.bind_vertex_array)(vao);
        (g.bind_buffer)(ARRAY_BUFFER, vbo);
        let stride = std::mem::size_of::<super::Vertex>() as i32;
        for (loc, n, off) in [(0, 2, 0usize), (1, 2, 8), (2, 4, 16)] {
            enable_vertex_attrib_array(loc);
            vertex_attrib_pointer(loc, n, FLOAT, 0, stride, off as *const c_void);
        }

        // Unpack state the game may have left set would misread the pixels.
        let q = |p: u32| {
            let mut v = 0;
            (g.get_integerv)(p, &mut v);
            v
        };
        let saved = [(UNPACK_ROW_LENGTH, q(UNPACK_ROW_LENGTH)), (UNPACK_SKIP_ROWS, q(UNPACK_SKIP_ROWS)), (UNPACK_SKIP_PIXELS, q(UNPACK_SKIP_PIXELS))];
        let pbo = q(PIXEL_UNPACK_BUFFER_BINDING);
        saved.iter().for_each(|&(p, _)| pixel_storei(p, 0));
        (g.bind_buffer)(PIXEL_UNPACK_BUFFER, 0);
        let mut atlas = 0;
        gen_textures(1, &mut atlas);
        (g.bind_texture)(TEXTURE_2D, atlas);
        let px = super::atlas_rgba();
        tex_image_2d(TEXTURE_2D, 0, RGBA8 as i32, super::ATLAS_W as i32, super::ATLAS_H as i32, 0, RGBA, UNSIGNED_BYTE, px.as_ptr().cast());
        for (p, v) in [(TEXTURE_MIN_FILTER, NEAREST), (TEXTURE_MAG_FILTER, NEAREST), (TEXTURE_WRAP_S, CLAMP_TO_EDGE), (TEXTURE_WRAP_T, CLAMP_TO_EDGE)] {
            tex_parameteri(TEXTURE_2D, p, v);
        }
        saved.iter().for_each(|&(p, v)| pixel_storei(p, v));
        (g.bind_buffer)(PIXEL_UNPACK_BUFFER, pbo as u32);
        Ok(Res { program, vao, vbo, atlas, loc_screen })
    }
}

#[cfg(windows)]
impl Canvas {
    /// Draws the list over the default framebuffer, `screen_w` x `screen_h` pixels (the viewport),
    /// leaving every GL state it touches as it found it. Render thread, GL context current.
    pub unsafe fn flush(&self, screen_w: f32, screen_h: f32) {
        if self.is_empty() || screen_w < 16.0 || screen_h < 16.0 {
            return;
        }
        let Some(g) = gl::fns() else { return };
        let q = |p: u32| {
            let mut v = 0;
            (g.get_integerv)(p, &mut v);
            v
        };
        // Only over the screen: not inside an offscreen pass.
        if q(gl::DRAW_FRAMEBUFFER_BINDING) != 0 {
            return;
        }
        let (program, vao, vbo) = (q(gl::CURRENT_PROGRAM), q(gl::VERTEX_ARRAY_BINDING), q(gl::ARRAY_BUFFER_BINDING));
        let active = q(gl::ACTIVE_TEXTURE);
        (g.active_texture)(gl::TEXTURE0);
        let (tex0, sampler0) = (q(gl::TEXTURE_BINDING_2D), q(gl::SAMPLER_BINDING));
        let blend_fn = [q(gl::BLEND_SRC_RGB), q(gl::BLEND_DST_RGB), q(gl::BLEND_SRC_ALPHA), q(gl::BLEND_DST_ALPHA)];
        let caps = [gl::BLEND, gl::DEPTH_TEST, gl::CULL_FACE, gl::SCISSOR_TEST].map(|c| (c, (g.is_enabled)(c) != 0));
        let mut depth_write = 0u8;
        (g.get_booleanv)(gl::DEPTH_WRITEMASK, &mut depth_write);

        if let Some(r) = gl::res(g) {
            (g.enable)(gl::BLEND);
            (g.blend_func)(gl::SRC_ALPHA, gl::ONE_MINUS_SRC_ALPHA);
            (g.disable)(gl::DEPTH_TEST);
            (g.disable)(gl::CULL_FACE);
            (g.disable)(gl::SCISSOR_TEST);
            (g.depth_mask)(0);
            (g.use_program)(r.program);
            (g.uniform2f)(r.loc_screen, screen_w, screen_h);
            (g.bind_vertex_array)(r.vao);
            (g.bind_buffer)(gl::ARRAY_BUFFER, r.vbo);
            (g.bind_sampler)(0, 0);
            (g.buffer_data)(gl::ARRAY_BUFFER, std::mem::size_of_val(self.verts.as_slice()) as isize, self.verts.as_ptr().cast(), gl::STREAM_DRAW);
            for b in &self.batches {
                (g.bind_texture)(gl::TEXTURE_2D, if b.tex == 0 { r.atlas } else { b.tex });
                (g.draw_arrays)(gl::TRIANGLES, b.first as i32, b.count as i32);
            }
        }

        (g.use_program)(program as u32);
        (g.bind_vertex_array)(vao as u32);
        (g.bind_buffer)(gl::ARRAY_BUFFER, vbo as u32);
        (g.bind_texture)(gl::TEXTURE_2D, tex0 as u32);
        (g.bind_sampler)(0, sampler0 as u32);
        (g.active_texture)(active as u32);
        let [sr, dr, sa, da] = blend_fn.map(|v| v as u32);
        (g.blend_func_separate)(sr, dr, sa, da);
        for (c, on) in caps {
            if on {
                (g.enable)(c)
            } else {
                (g.disable)(c)
            }
        }
        (g.depth_mask)(depth_write);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: [f32; 4] = [1.0; 4];

    fn tris(c: &Canvas) -> usize {
        assert_eq!(c.verts.len() % 3, 0);
        c.verts.len() / 3
    }

    #[test]
    fn vertex_layout() {
        assert_eq!(std::mem::size_of::<Vertex>(), 32);
    }

    #[test]
    fn line_is_a_quad_of_the_right_width() {
        let mut c = Canvas::new();
        c.line([0.0, 0.0], [10.0, 0.0], W, 2.0);
        assert_eq!(tris(&c), 2);
        let ys: Vec<f32> = c.verts.iter().map(|v| v.pos[1]).collect();
        assert!(ys.iter().all(|y| (y.abs() - 1.0).abs() < 1e-6));
        c.clear();
        c.line([5.0, 5.0], [5.0, 5.0], W, 2.0);
        assert!(c.is_empty());
    }

    #[test]
    fn rect_filled_uses_the_white_texel() {
        let mut c = Canvas::new();
        c.rect_filled([1.0, 2.0], [11.0, 22.0], [0.5, 0.5, 0.5, 1.0]);
        assert_eq!(tris(&c), 2);
        assert!(c.verts.iter().all(|v| v.uv == WHITE_UV && v.col == [0.5, 0.5, 0.5, 1.0]));
        assert_eq!(c.batches, vec![Batch { tex: 0, first: 0, count: 6 }]);
        // The white texel really is white and opaque.
        let px = atlas_rgba();
        let (x, y) = ((WHITE_UV[0] * ATLAS_W as f32) as usize, (WHITE_UV[1] * ATLAS_H as f32) as usize);
        assert_eq!(&px[(y * ATLAS_W + x) * 4..][..4], &[255; 4]);
    }

    #[test]
    fn rounded_rect_stays_inside_its_box() {
        let mut c = Canvas::new();
        c.rounded_rect_filled([0.0, 0.0], [40.0, 20.0], 6.0, W);
        assert!(tris(&c) > 4);
        assert!(c.verts.iter().all(|v| (-1e-4..=40.0001).contains(&v.pos[0]) && (-1e-4..=20.0001).contains(&v.pos[1])));
        // No corner point: the corners are cut.
        assert!(!c.verts.iter().any(|v| v.pos == [0.0, 0.0]));
        // A radius past half the height is clamped; zero is a plain rect.
        c.clear();
        c.rounded_rect_filled([0.0, 0.0], [40.0, 20.0], 0.0, W);
        assert_eq!(tris(&c), 2);
        c.clear();
        c.rounded_rect_stroke([0.0, 0.0], [40.0, 20.0], 100.0, W, 1.0);
        assert!(c.verts.iter().all(|v| v.pos[1] >= -0.6 && v.pos[1] <= 20.6));
    }

    #[test]
    fn circle_filled_points_on_the_radius() {
        let mut c = Canvas::new();
        c.circle_filled([50.0, 50.0], 10.0, W);
        assert!(tris(&c) >= 10);
        assert!(c.verts.iter().all(|v| ((v.pos[0] - 50.0).hypot(v.pos[1] - 50.0) - 10.0).abs() < 1e-3));
        c.clear();
        c.circle_stroke([0.0, 0.0], 10.0, W, 2.0);
        let r: Vec<f32> = c.verts.iter().map(|v| v.pos[0].hypot(v.pos[1])).collect();
        assert!(r.iter().all(|&r| (8.9..=11.1).contains(&r)), "{r:?}");
    }

    #[test]
    fn convex_poly_filled_is_a_fan() {
        let mut c = Canvas::new();
        c.convex_poly_filled(&[[0.0, 0.0], [10.0, 0.0], [12.0, 5.0], [5.0, 9.0], [0.0, 5.0]], W);
        assert_eq!(tris(&c), 3);
        assert!(c.verts.chunks(3).all(|t| t[0].pos == [0.0, 0.0]));
        c.clear();
        c.convex_poly_filled(&[[0.0, 0.0], [1.0, 1.0]], W);
        assert!(c.is_empty());
    }

    #[test]
    fn strokes_are_closed_rings() {
        let mut c = Canvas::new();
        c.rect_stroke([0.0, 0.0], [10.0, 10.0], W, 2.0);
        assert_eq!(tris(&c), 8);
        // Mitred: outer corners at (-1, -1) .. (11, 11).
        assert!(c.verts.iter().any(|v| (v.pos[0] + 1.0).abs() < 1e-4 && (v.pos[1] + 1.0).abs() < 1e-4));
        c.clear();
        c.triangle_stroke([0.0, 0.0], [10.0, 0.0], [0.0, 10.0], W, 1.0);
        assert_eq!(tris(&c), 6);
    }

    #[test]
    fn text_quads_per_inked_glyph() {
        let mut c = Canvas::new();
        c.text([10.4, 20.6], W, "A b");
        assert_eq!(tris(&c), 4); // the space draws nothing
        assert_eq!(c.verts[0].pos, [10.0, 21.0]);
        // 'b' starts two advances right.
        assert_eq!(c.verts[6].pos, [24.0, 21.0]);
        // Glyph UVs cover exactly its 7x13 texels.
        let (ox, oy) = glyph_origin(glyph_index('A'));
        assert_eq!(c.verts[0].uv, [ox as f32 / ATLAS_W as f32, oy as f32 / ATLAS_H as f32]);
        assert_eq!(c.verts[2].uv, [(ox + 7) as f32 / ATLAS_W as f32, (oy + 13) as f32 / ATLAS_H as f32]);
        c.clear();
        c.text([0.0, 0.0], W, "a\nb");
        assert_eq!(c.verts[6].pos, [0.0, 13.0]);
    }

    #[test]
    fn measure_text_matches_text() {
        let c = Canvas::new();
        assert_eq!(c.measure_text("abc"), [21.0, 13.0]);
        assert_eq!(c.measure_text("ab\nlonger"), [42.0, 26.0]);
        assert_eq!(c.measure_text("12.5°"), [35.0, 13.0]);
        assert_eq!(c.line_height(), 13.0);
    }

    #[test]
    fn special_glyphs_have_their_own_ink() {
        let q = glyph_index('?');
        let mut seen = std::collections::HashSet::new();
        for ch in ['°', '−', '·', '²', '×'] {
            let i = glyph_index(ch);
            assert_ne!(i, q, "{ch}");
            assert!(FONT[i].iter().any(|&r| r != 0), "{ch} blank");
            assert!(seen.insert(FONT[i]), "{ch} duplicate");
        }
        assert_ne!(FONT[glyph_index('−')], FONT[glyph_index('-')]);
        assert_eq!(glyph_index('é'), q);
        // Every ASCII glyph but the space has ink, inside its 7 columns.
        for i in 1..95 {
            assert!(FONT[i].iter().any(|&r| r != 0), "{:?} blank", (i as u8 + 0x20) as char);
            assert!(FONT[i].iter().all(|&r| r & 1 == 0));
        }
        // The atlas holds them where text samples them.
        let px = atlas_rgba();
        let (ox, oy) = glyph_origin(glyph_index('°'));
        let ink = (0..13).flat_map(|y| (0..7).map(move |x| (x, y))).filter(|&(x, y)| px[((oy + y) * ATLAS_W + ox + x) * 4 + 3] == 255).count();
        assert_eq!(ink, FONT[glyph_index('°')].iter().map(|r| r.count_ones() as usize).sum::<usize>());
        assert!(glyph_origin(FONT.len() - 1).1 + SLOT_H <= ATLAS_H);
    }
}
