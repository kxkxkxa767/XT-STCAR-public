//! Ground-plane rows and stripe templates for one frame. Work sharing ends
//! before emitting the observation; the original depth/position tie order is retained.
use super::{CAM_AHEAD_LIDAR, CAM_H, CX, CY, FX, FY, K1, K2, K3, P1, P2, bgr_at};
use rayon::prelude::*;
use std::ops::Range;

pub(super) struct Grid {
    pub nx: usize,
    pub ny: usize,
    pub x_min: f64,
    pub y_min: f64,
    pub dx: f64,
    pub dy: f64,
    pub heading: f64,
    pub pitch: f64,
}

pub(super) struct StripeCandidate {
    pub ix0: usize,
    pub stripes: usize,
    pub gaps: usize,
    pub cols: Vec<(usize, usize)>,
    pub score: f64,
}

struct RowScratch {
    luma: Vec<f32>,
    saturation: Vec<f32>,
    blue_minus_red: Vec<f32>,
    sorted_luma: Vec<f32>,
    sorted_sat: Vec<f32>,
}

impl RowScratch {
    fn new(ny: usize) -> Self {
        Self {
            luma: vec![0.; ny],
            saturation: vec![0.; ny],
            blue_minus_red: vec![0.; ny],
            sorted_luma: Vec::with_capacity(37),
            sorted_sat: Vec::with_capacity(37),
        }
    }
}

struct SearchScratch {
    inside: Vec<f32>,
    contrast: Vec<f32>,
    coverage: Vec<f32>,
    stripes: Vec<(usize, usize)>,
}

impl SearchScratch {
    fn new(ny: usize) -> Self {
        Self {
            inside: vec![0.; ny],
            contrast: vec![0.; ny],
            coverage: vec![0.; ny],
            stripes: Vec::with_capacity(ny.div_ceil(19)),
        }
    }
}

impl Grid {
    fn row(
        &self,
        image: (&[u8], usize, usize),
        ix: usize,
        valid: &mut [bool],
        w_map: &mut [f32],
        scratch: &mut RowScratch,
        rotation: [f64; 4],
    ) {
        let (bgr, w, h) = image;
        let ny = self.ny;
        let [ch, sh, cp, sp] = rotation;
        let xl = self.x_min + ix as f64 * self.dx;
        for (iy, available) in valid.iter_mut().enumerate() {
            let yl = self.y_min + iy as f64 * self.dy;
            let xc = xl * ch + yl * sh - CAM_AHEAD_LIDAR;
            let yc = -xl * sh + yl * ch;
            if xc <= 0.18 {
                continue;
            }
            let z_rot = xc * cp - CAM_H * sp;
            let y_rot = xc * sp + CAM_H * cp;
            if z_rot <= 0.05 {
                continue;
            }
            let xn = -yc / z_rot;
            let yn = y_rot / z_rot;
            let r2 = xn * xn + yn * yn;
            if r2 > 2.2 {
                continue;
            }
            let rad = 1.0 + r2 * (K1 + r2 * (K2 + r2 * K3));
            let xd = xn * rad + 2.0 * P1 * xn * yn + P2 * (r2 + 2.0 * xn * xn);
            let yd = yn * rad + P1 * (r2 + 2.0 * yn * yn) + 2.0 * P2 * xn * yn;
            let u = (FX * xd + CX).round() as isize;
            let v = (FY * yd + CY).round() as isize;
            if u >= 0 && (u as usize) < w && v >= 0 && (v as usize) < h {
                let (b, g, r) = bgr_at(bgr, w, u as usize, v as usize);
                let mx = b.max(g).max(r);
                let mn = b.min(g).min(r);
                scratch.luma[iy] = (0.114 * b + 0.587 * g + 0.299 * r) as f32;
                scratch.saturation[iy] = ((mx - mn) / mx.max(1.0)) as f32;
                scratch.blue_minus_red[iy] = (b - r) as f32;
                *available = true;
            }
        }
        let loc_y = &mut scratch.sorted_luma;
        let loc_s = &mut scratch.sorted_sat;
        let row_valid = valid.iter().filter(|&&v| v).count();
        if row_valid < 28 {
            return;
        }
        // Keep the valid cells of [iy - 18, iy + 18] sorted as the window moves.
        // Both quartiles use exactly the same row values as a fresh sort.
        loc_y.clear();
        loc_s.clear();
        let mut left = 0usize;
        let mut right = 0usize;
        for iy in 0..ny {
            while left < iy.saturating_sub(18) {
                let cell = left;
                if valid[cell] {
                    for (sorted, value) in [
                        (&mut *loc_y, scratch.luma[cell]),
                        (&mut *loc_s, scratch.saturation[cell]),
                    ] {
                        let pos = sorted.partition_point(|v: &f32| v.total_cmp(&value).is_lt());
                        debug_assert_eq!(sorted.get(pos), Some(&value));
                        sorted.remove(pos);
                    }
                }
                left += 1;
            }
            while right < (iy + 19).min(ny) {
                let cell = right;
                if valid[cell] {
                    for (sorted, value) in [
                        (&mut *loc_y, scratch.luma[cell]),
                        (&mut *loc_s, scratch.saturation[cell]),
                    ] {
                        let pos = sorted.partition_point(|v: &f32| v.total_cmp(&value).is_lt());
                        sorted.insert(pos, value);
                    }
                }
                right += 1;
            }
            if !valid[iy] || loc_y.len() < 12 {
                continue;
            }
            let bg_y = loc_y[loc_y.len() / 4];
            let bg_s = loc_s[(3 * loc_s.len()) / 4];
            let yv = scratch.luma[iy];
            let sat = scratch.saturation[iy];
            let br = scratch.blue_minus_red[iy];
            if br > 42.0 && sat > 0.24 {
                continue;
            }
            let dy_lum = yv - bg_y;
            if bg_s >= 0.18 {
                let low_sat = sat <= 0.26 && (sat <= bg_s - 0.10 || sat <= 0.15);
                if low_sat && yv >= 60.0 && dy_lum >= 14.0 {
                    w_map[iy] =
                        ((dy_lum / 36.0).min(1.0) * ((0.30 - sat) / 0.14).min(1.0)).max(0.0);
                } else if low_sat && yv >= 155.0 && (bg_s - sat) >= 0.22 {
                    w_map[iy] = ((bg_s - sat) / 0.35).clamp(0.0, 1.0);
                }
            } else if sat <= 0.22 && yv >= 115.0 && dy_lum >= 11.0 {
                w_map[iy] = ((dy_lum - 7.0) / 24.0).clamp(0.0, 1.0);
            }
        }
    }

    fn search(
        &self,
        pref_w: &[f32],
        pref_v: &[u16],
        depth_rows: usize,
        starts: Range<usize>,
        scratch: &mut SearchScratch,
    ) -> Option<StripeCandidate> {
        let (nx, ny) = (self.nx, self.ny);
        let col_mean_w = |r0: usize, r1: usize, iy: usize| -> f32 {
            if r1 <= r0 {
                return 0.0;
            }
            (pref_w[r1 * ny + iy] - pref_w[r0 * ny + iy]) / (r1 - r0) as f32
        };
        let col_mean_v = |r0: usize, r1: usize, iy: usize| -> f32 {
            if r1 <= r0 {
                return 0.0;
            }
            (pref_v[r1 * ny + iy] - pref_v[r0 * ny + iy]) as f32 / (r1 - r0) as f32
        };
        let mut best: Option<StripeCandidate> = None;
        let p_in = &mut scratch.inside;
        let q_col = &mut scratch.contrast;
        let win_v = &mut scratch.coverage;
        let cols = &mut scratch.stripes;
        let half_d = depth_rows / 2;
        for ix0 in starts {
            let b_lo = ix0.saturating_sub(6);
            let b_hi = ix0.saturating_sub(1).max(b_lo + 1);
            let a_lo = (ix0 + depth_rows + 2).min(nx - 1);
            let a_hi = (ix0 + depth_rows + 7).min(nx);
            let mut valid_cols = 0usize;
            let mut bef_sum = 0.0_f32;
            for iy in 0..ny {
                let wv = col_mean_v(ix0, ix0 + depth_rows, iy);
                win_v[iy] = wv;
                if wv > 0.6 {
                    valid_cols += 1;
                }
                let pin = col_mean_w(ix0, ix0 + depth_rows, iy);
                let pb = col_mean_w(b_lo, b_hi, iy);
                let pa = col_mean_w(a_lo, a_hi, iy);
                let p_near = col_mean_w(ix0, ix0 + half_d, iy);
                let p_far = col_mean_w(ix0 + half_d, ix0 + depth_rows, iy);
                p_in[iy] = pin;

                bef_sum += pb;
                q_col[iy] = p_near.min(p_far) - 0.55 * pb - 0.45 * pa;
            }
            if valid_cols < 42 {
                continue;
            }
            let bef_mean = (bef_sum / ny as f32) as f64;
            if bef_mean > 0.45 {
                continue;
            }
            for pitch_cm in [19usize, 21usize, 23usize] {
                let half_p = pitch_cm / 2;
                for phase in 0..pitch_cm {
                    let mut pos = phase;
                    let mut stripes_ok = 0usize;
                    let mut gaps_ok = 0usize;
                    let mut s_sum = 0.0_f64;
                    let mut g_sum = 0.0_f64;
                    cols.clear();
                    while pos + half_p <= ny {
                        let (slo, shi) = (pos, pos + half_p);
                        let v_avg: f32 = win_v[slo..shi].iter().sum::<f32>() / (shi - slo) as f32;
                        if v_avg >= 0.7 {
                            let clo = slo + 1;
                            let chi = (shi - 1).max(clo + 1);
                            let inv = 1.0 / (chi - clo) as f32;
                            let sq = (q_col[clo..chi].iter().sum::<f32>() * inv) as f64;
                            let sr = (p_in[clo..chi].iter().sum::<f32>() * inv) as f64;
                            if sq >= 0.30 && sr >= 0.40 {
                                stripes_ok += 1;
                                s_sum += sq;
                                cols.push((slo, shi));
                                let glo = shi;
                                let ghi = (pos + pitch_cm).min(ny);
                                if ghi >= glo + 4 {
                                    let g1 = glo + 1;
                                    let g2 = (ghi - 1).max(g1 + 1);
                                    let gv = (p_in[g1..g2].iter().sum::<f32>() / (g2 - g1) as f32)
                                        as f64;
                                    if gv <= 0.24 && (sr - gv) >= 0.26 {
                                        gaps_ok += 1;
                                        g_sum += gv;
                                    }
                                }
                            }
                        }
                        pos += pitch_cm;
                    }
                    if stripes_ok >= 3 && gaps_ok >= 2 {
                        let ms = s_sum / stripes_ok as f64;
                        let mg = g_sum / gaps_ok as f64;
                        let sc =
                            (ms - mg) * (stripes_ok as f64 / 4.0).min(1.0) * (1.0 - 0.5 * bef_mean);
                        if best.as_ref().is_none_or(|b| sc > b.score) {
                            best = Some(StripeCandidate {
                                ix0,
                                stripes: stripes_ok,
                                gaps: gaps_ok,
                                cols: cols.clone(),
                                score: sc,
                            });
                        }
                    }
                }
            }
        }
        best
    }

    pub(super) fn candidate(
        &self,
        bgr: &[u8],
        w: usize,
        h: usize,
        pool: Option<&rayon::ThreadPool>,
    ) -> Option<StripeCandidate> {
        let (nx, ny) = (self.nx, self.ny);
        let mut valid = vec![false; nx * ny];
        let mut w_map = vec![0.0_f32; nx * ny];
        let rotation = [
            self.heading.cos(),
            self.heading.sin(),
            self.pitch.cos(),
            self.pitch.sin(),
        ];
        let serial_rows = |white: &mut [f32], mask: &mut [bool]| {
            let mut scratch = RowScratch::new(ny);
            for (ix, (row, valid)) in white.chunks_mut(ny).zip(mask.chunks_mut(ny)).enumerate() {
                self.row((bgr, w, h), ix, valid, row, &mut scratch, rotation);
            }
        };
        if let Some(pool) = pool {
            // The calling worker handles its share while the other lanes run.
            let split = nx.div_ceil(1 + pool.current_num_threads());
            let (ours, other) = w_map.split_at_mut(split * ny);
            let (our_valid, their_valid) = valid.split_at_mut(split * ny);
            pool.in_place_scope(|scope| {
                scope.spawn(|_| {
                    other
                        .par_chunks_mut(ny)
                        .zip(their_valid.par_chunks_mut(ny))
                        .enumerate()
                        .with_min_len(6)
                        .for_each_init(
                            || RowScratch::new(ny),
                            |sc, (ix, (row, m))| {
                                self.row((bgr, w, h), ix + split, m, row, sc, rotation)
                            },
                        )
                });
                serial_rows(ours, our_valid);
            });
        } else {
            serial_rows(&mut w_map, &mut valid);
        }
        // Each column's prefix sum preserves the original sequence of f32 additions.
        let mut pref_w = vec![0.0_f32; (nx + 1) * ny];
        let mut pref_v = vec![0_u16; (nx + 1) * ny];
        for ix in 0..nx {
            let src = ix * ny;
            let dst = (ix + 1) * ny;
            for iy in 0..ny {
                pref_w[dst + iy] = pref_w[src + iy] + w_map[src + iy];
                pref_v[dst + iy] = pref_v[src + iy] + u16::from(valid[src + iy]);
            }
        }
        // Small blocks allow idle helpers to steal work from a busier image region.
        let mut jobs = Vec::new();
        for depth in [12usize, 15] {
            if nx <= depth + 5 {
                continue;
            }
            let end = nx - depth - 2;
            for start in (3..end).step_by(12) {
                jobs.push((depth, start..(start + 12).min(end)));
            }
        }
        let score = |scratch: &mut SearchScratch, (depth, range): &(usize, Range<usize>)| {
            self.search(&pref_w, &pref_v, *depth, range.clone(), scratch)
        };
        let mut tiles: Vec<Option<StripeCandidate>> = (0..jobs.len()).map(|_| None).collect();
        let serial_search = |slots: &mut [Option<StripeCandidate>],
                             work: &[(usize, Range<usize>)]| {
            let mut scratch = SearchScratch::new(ny);
            for (slot, job) in slots.iter_mut().zip(work) {
                *slot = score(&mut scratch, job);
            }
        };
        if let Some(pool) = pool {
            let split = jobs.len().div_ceil(1 + pool.current_num_threads());
            let (ours, theirs) = tiles.split_at_mut(split);
            let (first, rest) = jobs.split_at(split);
            pool.in_place_scope(|scope| {
                scope.spawn(|_| {
                    theirs.par_iter_mut().zip(rest.par_iter()).for_each_init(
                        || SearchScratch::new(ny),
                        |sc, (slot, job)| *slot = score(sc, job),
                    )
                });
                serial_search(ours, first);
            });
        } else {
            serial_search(&mut tiles, &jobs);
        }
        // Merge in the original search order, including exact score ties.
        let mut best: Option<StripeCandidate> = None;
        for entry in tiles.into_iter().flatten() {
            if best.as_ref().is_none_or(|b| entry.score > b.score) {
                best = Some(entry);
            }
        }
        best.filter(|b| b.score >= 0.25)
    }
}
