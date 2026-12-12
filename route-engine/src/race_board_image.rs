//! Visible panel outlines in image coordinates. Does not read the surveyed map or expected panel lengths.
use super::{NUM_COLS, WallColObs, undistort_pixel};

pub const MAX_BOUNDARIES: usize = 20;
const LEVELS: usize = 115;

#[derive(Clone, Copy, Debug, Default)]
pub struct Boundary {
    pub u: f32,
    pub xn: f32,
    pub yn: f32,
    /// +1 if the nearer surface is on the left, -1 if it is on the right.
    pub near_side: i8,
    pub confidence: f32,
    /// Difference between undistorted bottom and top of the visible near face.
    /// Zero when a complete edge pair cannot be seen.
    pub height_span: f32,
    pub bottom_yn: f32,
}
#[derive(Clone, Copy, Debug)]
pub struct BoardView {
    pub edges: [Boundary; MAX_BOUNDARIES],
    pub num_edges: u8,
    profile: [SurfaceColumn; NUM_COLS],
}
#[derive(Clone, Copy, Debug, Default)]
struct SurfaceColumn {
    top: u16,
    bottom: u16,
    coherent: bool,
    corrected: bool,
}
impl Default for BoardView {
    fn default() -> Self {
        Self {
            edges: [Boundary::default(); MAX_BOUNDARIES],
            num_edges: 0,
            profile: [SurfaceColumn::default(); NUM_COLS],
        }
    }
}
impl BoardView {
    /// Material-neutral contours are used only for the new depth observation.
    /// Legacy wall, cone, crosswalk and light features retain their existing inputs.
    pub fn supplement(&self, columns: &mut [WallColObs; NUM_COLS]) {
        let missing = columns.iter().filter(|v| v.valid).take(4).count() < 4;
        for (k, (sample, col)) in self.profile.iter().zip(columns.iter_mut()).enumerate() {
            if (!missing || col.valid || !sample.coherent) && !sample.corrected {
                continue;
            }
            let u = (8 + 10 * k) as f64;
            let b = f64::from(sample.bottom);
            let t = f64::from(sample.top);
            let (xn, yn) = undistort_pixel(u, b);
            let (_, yt) = undistort_pixel(u, t);
            *col = WallColObs {
                valid: true,
                u: u as f32,
                v_top: t as f32,
                v_bot: b as f32,
                xn: xn as f32,
                yn: yn as f32,
                yn_top: yt as f32,
                confidence: if col.valid { col.confidence } else { 0.53 },
                has_rail: false,
            };
        }
    }
}
#[derive(Clone, Copy, Default)]
struct Material {
    y: i16,
    cb: i16,
    cr: i16,
}
impl Material {
    #[inline]
    fn at(bgr: &[u8], w: usize, x: usize, y: usize) -> Self {
        let j = (y * w + x) * 3;
        let b = i32::from(bgr[j]);
        let g = i32::from(bgr[j + 1]);
        let r = i32::from(bgr[j + 2]);
        let sum = (b + g + r + 48).max(1);
        Self {
            y: ((r + 2 * g + b) / 4) as i16,
            cb: ((2 * b - g - r) * 128 / sum) as i16,
            cr: ((2 * r - g - b) * 128 / sum) as i16,
        }
    }
    #[inline]
    fn diff(self, b: Self) -> i16 {
        let chroma = (self.cb - b.cb).abs() + (self.cr - b.cr).abs();
        chroma + (self.y - b.y).abs() / 2
    }
}
#[derive(Clone, Copy, Default)]
struct Col {
    top: i16,
    bot: i16,
    u: i16,
    top_seen: bool,
    bot_seen: bool,
    valid: bool,
}
fn median3(a: i16, b: i16, c: i16) -> i16 {
    a.max(b.min(c)).min(b.max(c))
}
fn median_mat(a: Material, b: Material, c: Material) -> Material {
    Material {
        y: median3(a.y, b.y, c.y),
        cb: median3(a.cb, b.cb, c.cb),
        cr: median3(a.cr, b.cr, c.cr),
    }
}
fn image_column(bgr: &[u8], w: usize, h: usize, u: usize, nom_u: usize) -> Col {
    // Sampling positions are sensor pixels at 640x480; all returned coordinates use that calibration.
    let mut samples = [Material::default(); LEVELS];
    for (i, m) in samples.iter_mut().enumerate() {
        let y = ((12 + 4 * i) * h / 480).min(h - 1);
        *m = Material::at(bgr, w, u, y);
    }
    let mut best = Col::default();
    let mut best_score = 0;
    for center in [65usize, 69, 73] {
        let reference = median_mat(samples[center - 1], samples[center], samples[center + 1]);
        let endpoint = |direction: isize| -> (usize, bool) {
            let mut i = center as isize;
            let mut last = i;
            let mut rejected = 0;
            let mut local = reference;
            while i >= 0 && i < LEVELS as isize {
                let j = i as usize;
                let smooth = median_mat(
                    samples[j.saturating_sub(1)],
                    samples[j],
                    samples[(j + 1).min(LEVELS - 1)],
                );
                if smooth.diff(local) <= 16 && smooth.diff(reference) <= 52 {
                    local = Material {
                        y: (5 * local.y + smooth.y) / 6,
                        cb: (5 * local.cb + smooth.cb) / 6,
                        cr: (5 * local.cr + smooth.cr) / 6,
                    };
                    rejected = 0;
                    last = i;
                } else {
                    rejected += 1;
                    if rejected == 3 {
                        return (last as usize, true);
                    }
                }
                i += direction;
            }
            (last as usize, false)
        };
        let (top, ts) = endpoint(-1);
        let (bot, bs) = endpoint(1);
        let span = bot.saturating_sub(top);
        if span < 5 || (!ts && !bs) || (top > 68 || bot < 66) {
            continue;
        }
        // Contrast across an observed contour, independently of material hue or the presence of trim.
        let contrast = |i: usize, side: isize| {
            let outer = (i as isize + side * 4).clamp(0, (LEVELS - 1) as isize) as usize;
            samples[i].diff(samples[outer]).min(80) as i32
        };
        let score = (if ts { contrast(top, -1) } else { 0 })
            + (if bs { contrast(bot, 1) } else { 0 })
            + span.min(72) as i32 / 5
            + if ts && bs { 24 } else { 0 };
        if score > best_score {
            best_score = score;
            best = Col {
                top: (12 + 4 * top) as i16,
                bot: (12 + 4 * bot) as i16,
                u: nom_u as i16,
                top_seen: ts,
                bot_seen: bs,
                valid: true,
            };
        }
    }
    best
}
#[derive(Clone, Copy)]
struct Side {
    top: f64,
    bot: f64,
    ts: bool,
    bs: bool,
    res: f64,
    top_slope: f64,
    bottom_slope: f64,
}
impl Side {
    fn at(self, delta: f64) -> Self {
        Self {
            top: self.top + self.top_slope * delta,
            bot: self.bot + self.bottom_slope * delta,
            ..self
        }
    }
}
fn side_fit(cols: &[Col; NUM_COLS], i: isize, dir: isize, u: f64) -> Option<Side> {
    let mut xx = [0.; 4];
    let mut tt = [0.; 4];
    let mut bb = [0.; 4];
    let mut n = 0;
    let (mut st, mut sb) = (0, 0);
    for k in 0..5 {
        let j = i + dir * k;
        if !(0..NUM_COLS as isize).contains(&j) {
            break;
        }
        let c = cols[j as usize];
        if !c.valid {
            continue;
        }
        xx[n] = f64::from(c.u) - u;
        tt[n] = f64::from(c.top);
        bb[n] = f64::from(c.bot);
        st += usize::from(c.top_seen);
        sb += usize::from(c.bot_seen);
        n += 1;
        if n == 4 {
            break;
        }
    }
    if n < 3 {
        return None;
    }
    let fit = |yy: &[f64; 4]| {
        let mut a = [0.; 6];
        let mut k = 0;
        for h in 0..n {
            for j in h + 1..n {
                a[k] = (yy[j] - yy[h]) / (xx[j] - xx[h]);
                k += 1;
            }
        }
        a[..k].sort_unstable_by(f64::total_cmp);
        let slope = ((a[k / 2] + a[(k - 1) / 2]) * 0.5).clamp(-2., 2.);
        let mut ints = [0.; 4];
        for j in 0..n {
            ints[j] = yy[j] - slope * xx[j];
        }
        ints[..n].sort_unstable_by(f64::total_cmp);
        let base = (ints[n / 2] + ints[(n - 1) / 2]) * 0.5;
        let mut err = [0.; 4];
        for j in 0..n {
            err[j] = (yy[j] - slope * xx[j] - base).abs();
        }
        err[..n].sort_unstable_by(f64::total_cmp);
        (base, err[n - 2], slope)
    };
    let (top, rt, top_slope) = fit(&tt);
    let (bot, rb, bottom_slope) = fit(&bb);
    Some(Side {
        top,
        bot,
        ts: st + 1 >= n,
        bs: sb + 1 >= n,
        res: rt.max(rb),
        top_slope,
        bottom_slope,
    })
}
fn pixel_x(x: f64, w: usize) -> usize {
    ((x * w as f64 / 640.).round() as isize).clamp(0, w as isize - 1) as usize
}
fn pixel_y(y: f64, h: usize) -> usize {
    ((y * h as f64 / 480.).round() as isize).clamp(0, h as isize - 1) as usize
}
fn measured_line(
    bgr: &[u8],
    w: usize,
    h: usize,
    center: f64,
    ls: Side,
    rs: Side,
    sign: i8,
    extent: f64,
) -> Option<(f64, f64)> {
    let (near, far) = if sign > 0 { (ls, rs) } else { (rs, ls) };
    let mid_y = 0.5 * (near.top + near.bot);
    let left = (center - extent).max(3.) as i32;
    let right = (center + extent).min(636.) as i32;
    if right - left < 6 {
        return None;
    }
    let mut cuts = [(0., 0., 0.); 8];
    let mut n = 0usize;
    for (low, high) in [(near.top + 3., far.top - 3.), (far.bot + 3., near.bot - 3.)] {
        if high - low < 3. {
            continue;
        }
        for frac in [0.18, 0.40, 0.63, 0.83] {
            let v = low + (high - low) * frac;
            let y = pixel_y(v, h);
            let mat = |u: i32| Material::at(bgr, w, pixel_x(f64::from(u), w), y);
            let l = median_mat(mat(left - 2), mat(left), mat(left + 1));
            let r = median_mat(mat(right - 1), mat(right), mat(right + 2));
            let contrast = l.diff(r);
            if contrast < 10 {
                continue;
            }
            let mut strongest = 0i32;
            let mut ux = 0.;
            for u in left + 2..right - 1 {
                let x = mat(u - 2);
                let z = mat(u + 2);
                let q =
                    i32::from(x.diff(r) - x.diff(l) + z.diff(l) - z.diff(r)) + i32::from(x.diff(z));
                if q > strongest {
                    strongest = q;
                    ux = f64::from(u);
                }
            }
            if strongest > i32::from(contrast) * 2 && strongest > 24 {
                cuts[n] = (ux, v, f64::from(strongest));
                n += 1;
            }
        }
    }
    if n < 3 {
        return None;
    }
    let mut best: Option<(usize, f64, f64)> = None;
    for i in 0..n {
        for j in i..n {
            let (x, y, _) = cuts[i];
            let (x2, y2, _) = cuts[j];
            let slope = if (y2 - y).abs() > 12. {
                (x2 - x) / (y2 - y)
            } else {
                0.
            };
            if slope.abs() > 0.32 {
                continue;
            }
            let u = x + slope * (mid_y - y);
            let mut inliers = 0;
            let mut strength = 0.;
            for &(xx, yy, ss) in &cuts[..n] {
                if (xx - u - slope * (yy - mid_y)).abs() <= 3.5 {
                    inliers += 1;
                    strength += ss.min(160.);
                }
            }
            if best.is_none_or(|(m, v, _)| inliers > m || (inliers == m && strength > v)) {
                best = Some((inliers, strength, u));
            }
        }
    }
    let (inliers, strength, u) = best?;
    if inliers < 3 || inliers * 3 < n * 2 || (u - center).abs() > extent - 1. {
        return None;
    }
    Some((u, (strength / (115. * inliers as f64)).clamp(0.2, 1.)))
}
/// Locate the outermost coherent side of an observed occluding surface. A single trim piece
/// can create several vertical contrast peaks. The interior peak is not the depth boundary.
fn exterior(bgr: &[u8], w: usize, h: usize, cols: &[Col; NUM_COLS], e: &mut Boundary) {
    let u = f64::from(e.u);
    let sign = isize::from(e.near_side);
    let pivot = ((u - 8.) / 10.).round() as isize;
    let face = |direction: isize| -> Option<Col> {
        (2..=5)
            .filter_map(|d| {
                let k = pivot + d * direction;
                (0..NUM_COLS as isize)
                    .contains(&k)
                    .then(|| cols[k as usize])
            })
            .find(|v| v.valid)
    };
    let (Some(a), Some(b)) = (face(-sign), face(sign)) else {
        return;
    };
    let (top, bot) = (f64::from(a.top).max(17.), f64::from(a.bot).min(463.));
    let (lo, hi) = (f64::from(b.top), f64::from(b.bot));
    if bot - top < 35. || lo - top < 6. || bot - hi < 6. {
        return;
    }
    let mid = 0.5 * (top + bot);
    // The image of a physical vertical edge curves near the sides of this wide-angle lens.
    let horizontal = |x: f64, y: f64| {
        let (xn, yn) = undistort_pixel(x, y);
        xn / (0.9898 + 0.1426 * yn)
    };
    let b0 = horizontal(u, mid);
    let mut locations = [(0., 0usize, 0.); 12];
    for (k, (offset, y, frac)) in locations.iter_mut().enumerate() {
        let v = if k < 4 {
            top + (lo - top) * ([0.20, 0.40, 0.62, 0.83][k])
        } else if k < 8 {
            hi + (bot - hi) * ([0.17, 0.38, 0.6, 0.80][k - 4])
        } else {
            top + (bot - top) * ([0.32, 0.44, 0.56, 0.68][k - 8])
        };
        let mut x = u;
        for _ in 0..3 {
            let q = horizontal(x, v);
            let derivative = (horizontal(x + 1., v) - q).max(0.0008);
            x = (x - (q - b0) / derivative).clamp(2., 637.);
        }
        *offset = x - u;
        *y = pixel_y(v, h);
        *frac = v - mid;
    }
    let max_out = (0.12 * (bot - top)).round().clamp(12., 42.) as i32;
    let mut peaks = [0.; 50];
    for d in -5..=max_out {
        let mut best: f64 = 0.;
        for slope in [-0.065, 0., 0.065] {
            let mut votes = [0u8; 3];
            let mut energy = [0.; 3];
            let mut interior = [Material::default(); 12];
            for (k, &(offset, y, dy)) in locations.iter().enumerate() {
                let x = u + (sign * d as isize) as f64 + offset + dy * slope;
                let near = Material::at(bgr, w, pixel_x(x - 2.5 * sign as f64, w), y);
                let far = Material::at(bgr, w, pixel_x(x + 2.5 * sign as f64, w), y);
                interior[k] = near;
                let q = near.diff(far);
                if q >= 12 {
                    votes[k / 4] += 1;
                    energy[k / 4] += f64::from(q.min(65));
                }
            }
            if votes[0] < 2 || votes[1] < 2 || votes.iter().sum::<u8>() < 7 {
                continue;
            }
            let paint = median_mat(interior[1], interior[5], interior[10]);
            let consistent = interior.iter().filter(|v| v.diff(paint) < 46).count();
            if consistent < 6 {
                continue;
            }
            let q =
                (energy[0].min(energy[1]) + 0.26 * energy[2]) * (0.4 + 0.05 * consistent as f64);
            best = best.max(q);
        }
        peaks[(d + 5) as usize] = best;
    }
    let peak = peaks.iter().copied().fold(0f64, f64::max);
    if peak < 38. {
        return;
    }
    let chosen = (-3..=max_out - 1).rev().find(|&d| {
        let k = (d + 5) as usize;
        peaks[k] >= 0.57 * peak
            && peaks[k] >= 38.
            && peaks[k] >= peaks[k - 1]
            && peaks[k] >= peaks[k + 1]
    });
    if let Some(d) = chosen {
        let x = u + (d as isize * sign) as f64;
        let (xn, yn) = undistort_pixel(x, mid);
        e.u = x as f32;
        e.xn = xn as f32;
        e.yn = yn as f32;
    }
}

// Recheck the two surfaces outside the vertical trim or tape, using only measured contours.
fn confirmed_depth(cols: &[Col; NUM_COLS], e: &Boundary, floor_bleed: bool) -> bool {
    let u = f64::from(e.u);
    let sign = i16::from(e.near_side);
    let profile = |d: i16| -> Option<(f64, f64, f64)> {
        let mut xs = [0.; 7];
        let mut top = [0.; 7];
        let mut bottom = [0.; 7];
        let mut n = 0;
        for cell in cols {
            let x = f64::from(cell.u) - u;
            let z = x * f64::from(d);
            if z <= 12. || z >= 70. || !cell.valid || !cell.top_seen || !cell.bot_seen {
                continue;
            }
            xs[n] = x;
            top[n] = f64::from(cell.top);
            bottom[n] = f64::from(cell.bot);
            n += 1;
        }
        if n < 3 {
            return None;
        }
        let median = |s: &mut [f64]| {
            s.sort_unstable_by(f64::total_cmp);
            (s[s.len() / 2] + s[(s.len() - 1) / 2]) * 0.5
        };
        let line = |ys: &[f64; 7]| {
            let mut slopes = [0.; 21];
            let mut j = 0;
            for a in 0..n {
                for b in a + 1..n {
                    slopes[j] = (ys[b] - ys[a]) / (xs[b] - xs[a]);
                    j += 1;
                }
            }
            let slope = median(&mut slopes[..j]);
            let mut intercept = [0.; 7];
            for k in 0..n {
                intercept[k] = ys[k] - slope * xs[k];
            }
            let b = median(&mut intercept[..n]);
            for r in &mut intercept[..n] {
                *r = (*r - b).abs();
            }
            (b, median(&mut intercept[..n]))
        };
        let (t, rt) = line(&top);
        let (b, rb) = line(&bottom);
        Some((t, b, rt.max(rb)))
    };
    let (Some((nt, nb, nr)), Some((ft, fb, fr))) = (profile(-sign), profile(sign)) else {
        return false;
    };
    let top = ft - nt;
    let bot = nb - fb;
    let minimum = if floor_bleed { 2.0 } else { 3.0 };
    let ratio = if floor_bleed { 1.14 } else { 1.43 };
    top.min(bot) > minimum
        && nb - nt > ratio * (fb - ft).max(6.)
        && top.min(bot) > 0.15 * top.max(bot)
        && nr.max(fr) < 6.5
        && (!floor_bleed || top + bot > 13.)
}

/// A painted floor can satisfy precisely the same blue test as the wall. Seek a persistent
/// material transition within that run; a narrow highlight or tape across the face returns
/// to the original material and cannot move the foot of the panel.
fn observed_foot(bgr: &[u8], w: usize, h: usize, u: usize, col: Col) -> Col {
    if !col.valid || col.bot - col.top < 47 || col.bot < 290 {
        return col;
    }
    let sample = |v: i16| Material::at(bgr, w, u, pixel_y(f64::from(v), h));
    let base = col.bot;
    let seed = 281_i16.clamp(col.top + 6, base - 9);
    let face = median_mat(sample(seed - 4), sample(seed), sample(seed + 4));
    let tail = median_mat(sample(base - 17), sample(base - 12), sample(base - 7));
    if face.diff(tail) < 15 {
        return col;
    }
    let lo = (col.top + 15).max(265);
    let hi = base - 17;
    let mut best = (0i32, base);
    for y in (lo..=hi).step_by(2) {
        let before = median_mat(sample(y - 9), sample(y - 5), sample(y - 2));
        let inside = median_mat(sample(y + 1), sample(y + 4), sample(y + 7));
        let far = median_mat(
            sample((y + 14).min(base - 4)),
            sample((y + 22).min(base - 4)),
            sample((y + 33).min(base - 4)),
        );
        let boundary = before.diff(inside);
        let change = before.diff(far);
        let prior = before.diff(face);
        if boundary < 15 || change < 13 || prior > 29 || before.diff(tail) < 13 {
            continue;
        }
        if far.diff(tail) > before.diff(tail) + 7 {
            continue;
        }
        // Prefer the face-to-floor interface. A stronger second transition deeper in the floor
        // cannot take its place once the samples above it already have the floor's appearance.
        let score = 2 * i32::from(boundary.min(65)) + i32::from(change.min(58))
            - 3 * i32::from(prior)
            - i32::from(before.diff(sample(y - 14)).min(24));
        if score > best.0 {
            best = (score, y);
        }
    }
    if best.0 >= 46 {
        Col { bot: best.1, ..col }
    } else {
        col
    }
}

/// A short T-junction can remain visible when the farther board has the same paint
/// and its long-range slope is interrupted by a person or a shadow.
fn short_occlusion(cols: &[Col; NUM_COLS], e: Boundary, secondary: bool) -> bool {
    let sign = isize::from(e.near_side);
    let center = ((e.u - 8.) / 10.).round() as isize;
    let mut upper = [0i16; 4];
    let mut lower = [0i16; 4];
    let mut n = 0;
    for k in 1..=4 {
        let a = center - sign * k;
        let b = center + sign * k;
        if !(0..NUM_COLS as isize).contains(&a) || !(0..NUM_COLS as isize).contains(&b) {
            continue;
        }
        let near = cols[a as usize];
        let far = cols[b as usize];
        if !(near.valid
            && far.valid
            && near.top_seen
            && far.top_seen
            && near.bot_seen
            && far.bot_seen)
        {
            continue;
        }
        upper[n] = far.top - near.top;
        lower[n] = near.bot - far.bot;
        n += 1;
    }
    if n < 2 {
        return false;
    }
    let majority = (n + 1) / 2;
    upper[..n].sort_unstable();
    lower[..n].sort_unstable();
    upper[n - majority] >= if secondary { 5 } else { 8 }
        && lower[n - majority] >= if secondary { 4 } else { 5 }
        && upper[n - majority] + lower[n - majority] >= if secondary { 17 } else { 20 }
}

fn depth_candidates(
    bgr: &[u8],
    w: usize,
    h: usize,
    cols: &[Col; NUM_COLS],
    corrected: &[bool; NUM_COLS],
) -> [(f64, Boundary); NUM_COLS] {
    let mut candidates = [(0.0f64, Boundary::default()); NUM_COLS];
    let pixel = |i: usize| (8 + 10 * i) as f64;
    let left: [Option<Side>; NUM_COLS] =
        std::array::from_fn(|i| side_fit(cols, i as isize, -1, pixel(i)));
    let right: [Option<Side>; NUM_COLS] =
        std::array::from_fn(|i| side_fit(cols, i as isize, 1, pixel(i)));

    for k in 1..(NUM_COLS - 2) {
        let mid = f64::from(cols[k].u.max((8 + k * 10) as i16)) + 5.;
        for skip in [0isize, 1, 2] {
            let li = k as isize - skip;
            let ri = k as isize + 1 + skip;
            if li < 0 || ri >= NUM_COLS as isize {
                continue;
            }
            let (li, ri) = (li as usize, ri as usize);
            let (Some(ls), Some(rs)) = (left[li], right[ri]) else {
                continue;
            };
            let (ls, rs) = (ls.at(mid - pixel(li)), rs.at(mid - pixel(ri)));
            if ls.res.max(rs.res) > 7. {
                continue;
            }
            let dj = ls.bot - rs.bot;
            let tj = rs.top - ls.top;
            let both = ls.ts && rs.ts && ls.bs && rs.bs;
            let bleed = corrected[k] || corrected[k + 1];
            let compatible = if both {
                dj * tj > 0.
                    && dj.abs().min(tj.abs()) > if bleed { 2.5 } else { 4. }
                    && dj.abs() + tj.abs() > if bleed { 14. } else { 21. }
            } else {
                (dj * tj >= -8.) && (dj.abs().max(tj.abs()) > 21.)
            };
            if !compatible {
                continue;
            }
            let sign = if dj.abs() >= tj.abs() {
                dj.signum() as i8
            } else {
                tj.signum() as i8
            };
            let extent = (10.0 + 10. * skip as f64).max(14.);
            let Some((u, confidence)) = measured_line(bgr, w, h, mid, ls, rs, sign, extent) else {
                continue;
            };
            let near = if sign > 0 { ls } else { rs };
            let ref_y = (near.bot + near.top) * 0.5;
            let (xn, yn) = undistort_pixel(u, ref_y);
            let (_, yt) = undistort_pixel(u, near.top);
            let (_, yb) = undistort_pixel(u, near.bot);
            let strength = (dj.abs() + tj.abs()).min(120.) * confidence
                / (1. + 0.35 * skip as f64 + 0.6 * ls.res.max(rs.res));
            if strength > candidates[k].0 {
                candidates[k] = (
                    strength,
                    Boundary {
                        u: u as f32,
                        xn: xn as f32,
                        yn: yn as f32,
                        near_side: sign,
                        confidence: confidence as f32,
                        height_span: if near.ts && near.bs && near.top > 27. && near.bot < 460. {
                            (yb - yt) as f32
                        } else {
                            0.
                        },
                        bottom_yn: yb as f32,
                    },
                );
            }
        }
    }
    candidates
}
/// Segment visible wall surfaces using observed top/bottom continuations and signed occlusion.
pub(super) fn extract(
    bgr: &[u8],
    w: usize,
    h: usize,
    masked: &[bool; NUM_COLS],
    painted: &[WallColObs; NUM_COLS],
) -> BoardView {
    let mut view = BoardView::default();
    let mut cols = [Col::default(); NUM_COLS];
    if w < 64 || h < 64 || bgr.len() < 3 * w * h {
        return view;
    }
    let mut original_bottom = [0i16; NUM_COLS];
    for (i, c) in cols.iter_mut().enumerate() {
        let u = (8 + i * 10).min(639);
        // Prefer a measured paint contour supported by neighbouring samples. Trim is optional.
        let paint = painted[i];
        let consistent = paint.valid
            && paint.confidence >= 0.43
            && paint.v_bot - paint.v_top >= 20.
            && (i.saturating_sub(2)..(i + 3).min(NUM_COLS)).any(|j| {
                j != i
                    && painted[j].valid
                    && (painted[j].v_top - paint.v_top).abs() < 24.
                    && (painted[j].v_bot - paint.v_bot).abs() < 24.
            });
        *c = if consistent {
            Col {
                u: u as i16,
                top: paint.v_top.round() as i16,
                bot: paint.v_bot.round() as i16,
                valid: true,
                top_seen: paint.v_top > 26.,
                bot_seen: paint.v_bot < 465.,
            }
        } else {
            image_column(bgr, w, h, pixel_x(u as f64, w), u)
        };
        original_bottom[i] = c.bot;
        if consistent {
            *c = observed_foot(bgr, w, h, pixel_x(u as f64, w), *c);
        }
    }
    let proposed = cols.map(|v| v.bot);
    let mut corrected = [false; NUM_COLS];
    for k in 0..NUM_COLS {
        if original_bottom[k] - proposed[k] < 13 {
            continue;
        }
        let votes = (k.saturating_sub(4)..(k + 5).min(NUM_COLS))
            .filter(|&j| {
                original_bottom[j] - proposed[j] >= 13
                    && (proposed[k] - proposed[j]).unsigned_abs() <= 16 + 4 * k.abs_diff(j) as u16
            })
            .count();
        if votes >= 4 {
            corrected[k] = true;
        } else {
            cols[k].bot = original_bottom[k];
        }
    }
    for (k, b) in cols.iter().enumerate() {
        if !b.valid {
            continue;
        }
        let coherent = k > 0
            && k + 1 < NUM_COLS
            && !masked[k]
            && b.top_seen
            && b.bot_seen
            && b.bot - b.top >= 27
            && {
                let (a, c) = (cols[k - 1], cols[k + 1]);
                a.valid
                    && c.valid
                    && (a.bot - 2 * b.bot + c.bot).abs() <= 14
                    && (a.top - 2 * b.top + c.top).abs() <= 14
            };
        view.profile[k] = SurfaceColumn {
            top: b.top as u16,
            bottom: b.bot as u16,
            coherent,
            corrected: corrected[k] && !masked[k],
        };
    }
    let candidates = depth_candidates(bgr, w, h, &cols, &corrected);
    let mut order: [usize; NUM_COLS] = std::array::from_fn(|i| i);
    order.sort_unstable_by(|&a, &b| candidates[b].0.total_cmp(&candidates[a].0));
    for k in order {
        let (strength, e) = candidates[k];
        if strength < 7. || usize::from(view.num_edges) >= MAX_BOUNDARIES {
            break;
        }
        if view.edges[..view.num_edges as usize]
            .iter()
            .any(|old| (old.u - e.u).abs() < 17.)
        {
            continue;
        }
        view.edges[view.num_edges as usize] = e;
        view.num_edges += 1;
    }
    let mut repeated = [false; MAX_BOUNDARIES];
    for (j, e) in view.edges[..view.num_edges as usize].iter_mut().enumerate() {
        repeated[j] = candidates
            .iter()
            .filter(|(score, other)| {
                *score >= 7.
                    && other.near_side == e.near_side
                    && other.confidence > 0.62
                    && (other.u - e.u).abs() <= 5.5
            })
            .count()
            >= 3;
        exterior(bgr, w, h, &cols, e);
    }
    let mut count = 0;
    for i in 0..view.num_edges as usize {
        let e = view.edges[i];
        let idx = ((e.u - 8.) / 10.).round().clamp(0., 63.) as usize;
        let bleed = (idx.saturating_sub(5)..(idx + 6).min(NUM_COLS))
            .filter(|&k| corrected[k])
            .count()
            >= 4;
        if confirmed_depth(&cols, &e, bleed)
            || (bleed && e.confidence >= 0.64 && (repeated[i] || short_occlusion(&cols, e, false)))
        {
            view.edges[count] = e;
            count += 1;
        }
    }
    view.num_edges = count as u8;
    if corrected.iter().filter(|&&c| c).take(4).count() >= 4 {
        // In a locally merged board and floor, the independently sampled material profile
        // may retain the vertical junction even where people obscure the long upper contour.
        let mut material = [Col::default(); NUM_COLS];
        for (k, col) in material.iter_mut().enumerate() {
            if corrected[k.saturating_sub(9)..(k + 10).min(NUM_COLS)]
                .iter()
                .any(|&v| v)
            {
                let u = (8 + 10 * k).min(639);
                *col = image_column(bgr, w, h, pixel_x(u as f64, w), u);
            }
        }
        let candidates = depth_candidates(bgr, w, h, &material, &[false; NUM_COLS]);
        let mut indices: [usize; NUM_COLS] = std::array::from_fn(|k| k);
        indices.sort_unstable_by(|&a, &b| candidates[b].0.total_cmp(&candidates[a].0));
        for k in indices {
            let (strength, mut e) = candidates[k];
            if strength <= 0. || view.num_edges as usize == MAX_BOUNDARIES {
                break;
            }
            let idx = ((e.u - 8.) / 10.).round().clamp(0., 63.) as usize;
            if e.confidence < 0.60
                || (idx.saturating_sub(5)..(idx + 6).min(NUM_COLS))
                    .filter(|&j| corrected[j])
                    .count()
                    < 4
                || view.edges[..view.num_edges as usize]
                    .iter()
                    .any(|v| (v.u - e.u).abs() < 17.)
                || !short_occlusion(&cols, e, true)
            {
                continue;
            }
            e.confidence *= 0.72;
            view.edges[view.num_edges as usize] = e;
            view.num_edges += 1;
        }
    }
    view.edges[..view.num_edges as usize].sort_unstable_by(|a, b| a.u.total_cmp(&b.u));
    view
}
#[cfg(test)]
mod tests {
    use super::super::extract_visual_frame;
    fn scene(cut: Option<usize>, seam: bool, blue_floor: bool) -> Vec<u8> {
        let mut pixels = vec![0; 640 * 480 * 3];
        for (i, p) in pixels.chunks_exact_mut(3).enumerate() {
            let (x, y) = (i % 640, i / 640);
            let near = cut.is_some_and(|tip| x >= tip);
            let (top, bottom) = if blue_floor {
                if near { (208, 322) } else { (238, 305) }
            } else if near {
                (167, 365)
            } else {
                (236, 310)
            };
            let face = (top..bottom).contains(&y);
            let color = if face && seam && x.abs_diff(284) <= 3 {
                [181, 183, 182]
            } else if face && blue_floor {
                [200, 105, 12]
            } else if face {
                [137, 139, 128]
            } else if y < top {
                [217, 218, 214]
            } else if blue_floor && (350 + x / 12..355 + x / 12).contains(&y) {
                [208, 217, 215]
            } else if blue_floor {
                [179, 134, 48]
            } else {
                [73, 99, 74]
            };
            p.copy_from_slice(&color);
        }
        pixels
    }
    #[test]
    fn bare_same_paint_tracks_the_actual_cut_at_different_lengths() {
        for tip in [162, 389] {
            let pixels = scene(Some(tip), false, false);
            let frame = extract_visual_frame(&pixels, 640, 480, 1, 0.);
            let obs = &frame.observed_boards;
            assert!(
                obs.edges[..obs.num_edges as usize]
                    .iter()
                    .any(|e| e.near_side == -1 && (e.u - tip as f32).abs() < 11.),
                "cut {tip}"
            );
        }
    }
    #[test]
    fn a_join_or_an_indistinguishable_overlap_is_not_a_depth_step() {
        for seam in [false, true] {
            let pixels = scene(None, seam, false);
            let frame = extract_visual_frame(&pixels, 640, 480, 1, 0.);
            assert_eq!(frame.observed_boards.num_edges, 0, "seam {seam}");
        }
    }
    #[test]
    fn blue_floor_and_a_painted_floor_line_do_not_replace_the_wall_foot() {
        let pixels = scene(Some(182), false, true);
        let frame = extract_visual_frame(&pixels, 640, 480, 1, 0.);
        let view = &frame.observed_boards;
        assert!(
            view.edges[..view.num_edges as usize]
                .iter()
                .any(|e| e.near_side == -1 && (e.u - 182.).abs() < 13.)
        );
        assert!(
            view.profile[20].bottom.abs_diff(322) < 7,
            "observed foot {}",
            view.profile[20].bottom
        );
    }
}
