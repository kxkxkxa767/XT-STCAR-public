//! Decode a race camera frame into its existing 640 × 480 BGR buffer.
use zune_core::{bytestream::ZCursor, colorspace::ColorSpace, options::DecoderOptions};
use zune_jpeg::JpegDecoder;

// Keep the concrete decoder instantiation in the camera crate. The K1 build
// can tune it independently of the caller, including under ThinLTO.
#[inline(never)]
pub fn decode_bgr_640x480(frame: &[u8], pixels: &mut [u8]) -> bool {
    let options = DecoderOptions::default()
        .jpeg_set_out_colorspace(ColorSpace::BGR)
        .set_max_width(640)
        .set_max_height(480);
    let mut decoder = JpegDecoder::new_with_options(ZCursor::new(frame), options);
    if decoder.decode_headers().is_err() || decoder.dimensions() != Some((640, 480)) {
        return false;
    }
    if decoder.input_colorspace() != Some(ColorSpace::YCbCr) {
        return decoder.decode_into(pixels).is_ok();
    }
    let Some(image) = pixels.get_mut(..640 * 480 * 3) else {
        return false;
    };
    decoder.set_options(options.jpeg_set_out_colorspace(ColorSpace::YCbCr));
    if decoder.decode_into(image).is_err() {
        return false;
    }
    // Match zune-jpeg's full-range BT.601 coefficients and rounding. A contiguous
    // pass lets the K1 vectorize across its full register width.
    for pixel in image.chunks_exact_mut(3) {
        let y = i32::from(pixel[0]) * 16_384 + 8_191;
        let cb = i32::from(pixel[1]) - 128;
        let cr = i32::from(pixel[2]) - 128;
        pixel[0] = ((y + cb * 29_032) >> 14).clamp(0, 255) as u8;
        pixel[1] = ((y - cb * 5_638 - cr * 11_700) >> 14).clamp(0, 255) as u8;
        pixel[2] = ((y + cr * 22_970) >> 14).clamp(0, 255) as u8;
    }
    true
}
