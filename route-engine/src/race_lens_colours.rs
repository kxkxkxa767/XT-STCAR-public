//! Pixel classifications shared by the portable and K1 camera workers.
pub const RED: u8 = 1;
pub const GREEN: u8 = 2;
pub const WHITE_CORE: u8 = 4;
// Optional geometric witness only. A central cover never contributes a colour vote.
pub const COVER_MARKER: u8 = 8;

pub fn lens_colours((b, g, r): (u8, u8, u8)) -> u8 {
    let (b, g, r) = (i32::from(b), i32::from(g), i32::from(r));
    let red = r >= 72 && 5 * r >= 8 * g && r - b >= 28 && 100 * (g - b) < 33 * (r - b) + 160;
    let green = g >= 26 && 100 * g >= 86 * r && g - b >= 7 && 2 * g - r - b >= 10;
    let cover = r >= 120
        && r - b >= 88
        && g - b >= 23
        && 100 * (g - b) >= 28 * (r - b)
        && 100 * (g - b) <= 77 * (r - b);
    u8::from(red) * RED
        | u8::from(green) * GREEN
        | u8::from(r.min(g).min(b) >= 218) * WHITE_CORE
        | u8::from(cover) * COVER_MARKER
}

/// Colour candidates in the top three quarters of a 640 × 480 BGR frame.
/// Keep the zero border around the half-resolution mask for the flood fill.
#[inline(never)]
pub fn fill_640x480(bgr: &[u8], coarse: &mut [u8]) {
    for y in 0..180 {
        for x in 0..320 {
            let i = (y * 2 * 640 + x * 2) * 3;
            coarse[(y + 1) * 322 + x + 1] = lens_colours((bgr[i], bgr[i + 1], bgr[i + 2]));
        }
    }
}

/// Index of the first nonzero mask byte. Flood fill only clears bits, so resuming
/// after its seed preserves row-major component order, including overlapping colours.
pub fn next_foreground(mask: &[u8]) -> Option<usize> {
    let words = mask.chunks_exact(8);
    let tail = words.remainder();
    for (i, bytes) in words.enumerate() {
        let word = u64::from_le_bytes(bytes.try_into().unwrap());
        if word != 0 {
            return Some(i * 8 + (word.trailing_zeros() / 8) as usize);
        }
    }
    tail.iter().position(|&byte| byte != 0).map(|i| mask.len() - tail.len() + i)
}
