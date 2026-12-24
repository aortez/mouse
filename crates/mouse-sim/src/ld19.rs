//! Offline decoder for a raw LD19 serial capture. Angles stay in the
//! sensor frame. Mount calibration and occlusion handling belong downstream.

const HEADER: [u8; 2] = [0x54, 0x2c];
const FRAME_LEN: usize = 47;
const SAMPLE_COUNT: usize = 12;

#[derive(Debug, Default)]
pub struct Recording {
    pub frames: Vec<Frame>,
    /// Complete candidate packets that failed the checksum.
    pub crc_errors: usize,
    /// Bytes discarded while searching for the next valid packet.
    pub skipped_bytes: usize,
    /// Bytes in a possible incomplete packet at end of input.
    pub trailing_bytes: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    /// Byte offset in the original capture.
    pub offset: usize,
    pub speed_dps: u16,
    /// Raw device time, which may wrap or reset.
    pub timestamp_ms: u16,
    pub samples: [Sample; SAMPLE_COUNT],
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sample {
    /// Clockwise from the scanner's zero direction, in [0, 360).
    pub angle_deg: f64,
    /// Zero represents an unknown range and never establishes free space.
    pub range_mm: u16,
    pub confidence: u8,
}

/// Recover all checksum-valid packets, even when recording starts mid-scan.
/// The device has no packet sequence number, so entirely missing packets
/// cannot be counted from framing errors alone.
pub fn decode(bytes: &[u8]) -> Recording {
    let mut result = Recording::default();
    let mut offset = 0;
    while offset < bytes.len() {
        let rest = &bytes[offset..];
        if rest.starts_with(&HEADER) || rest == &HEADER[..1] {
            let Some(packet) = rest.get(..FRAME_LEN) else {
                result.trailing_bytes = rest.len();
                break;
            };
            if crc8(&packet[..FRAME_LEN - 1]) == packet[FRAME_LEN - 1] {
                result.frames.push(parse_frame(packet, offset));
                offset += FRAME_LEN;
                continue;
            }
            result.crc_errors += 1;
        }
        // A dropped byte can put the next header inside the failed packet.
        result.skipped_bytes += 1;
        offset += 1;
    }
    result
}

fn parse_frame(packet: &[u8], offset: usize) -> Frame {
    let word = |i: usize| u16::from_le_bytes([packet[i], packet[i + 1]]);
    // Both endpoints are samples. Twelve returns span eleven intervals.
    let start = f64::from(word(4));
    let span = (f64::from(word(42)) - start).rem_euclid(36_000.0);
    let samples = std::array::from_fn(|i| {
        let angle = start + span * i as f64 / (SAMPLE_COUNT - 1) as f64;
        let pos = 6 + i * 3;
        Sample {
            angle_deg: angle.rem_euclid(36_000.0) / 100.0,
            range_mm: word(pos),
            confidence: packet[pos + 2],
        }
    });
    Frame {
        offset,
        speed_dps: word(2),
        timestamp_ms: word(44),
        samples,
    }
}

pub fn crc8(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for byte in bytes {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x4d
            } else {
                crc << 1
            };
        }
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::*;

    // Synthetic packet with independently calculated CRC, spanning 356° to 4.8°.
    const PACKET: [u8; FRAME_LEN] = [
        0x54, 0x2c, 16, 14, 16, 139, 0, 0, 200, 232, 3, 201, 242, 3, 202, 252, 3, 203, 6, 4, 204,
        16, 4, 205, 26, 4, 206, 36, 4, 207, 46, 4, 208, 56, 4, 209, 66, 4, 210, 76, 4, 211, 224, 1,
        57, 48, 0x41,
    ];

    #[test]
    fn preserves_measurements_and_interpolates_across_zero() {
        let run = decode(&PACKET);
        let frame = &run.frames[0];
        assert_eq!((frame.speed_dps, frame.timestamp_ms), (3600, 12345));
        let points = &frame.samples;
        assert_eq!(points[0].range_mm, 0);
        assert_eq!(points[0].angle_deg, 356.0);
        assert_eq!(points[5].angle_deg, 0.0);
        assert_eq!(points[11].angle_deg, 4.8);
        assert_eq!((points[11].range_mm, points[11].confidence), (1100, 211));
    }

    #[test]
    fn recovers_after_corruption_and_a_lost_byte() {
        let mut damaged = PACKET;
        damaged[30] ^= 1;
        let bytes = [&[0xff][..], &damaged, &PACKET[..46], &PACKET].concat();
        let run = decode(&bytes);
        assert_eq!(run.frames.len(), 1);
        assert_eq!(run.frames[0].offset, 94);
        assert_eq!(run.crc_errors, 2);
        assert_eq!(run.skipped_bytes, 94);
        assert_eq!(run.trailing_bytes, 0);
    }

    #[test]
    fn reports_every_truncated_suffix_separately_from_junk() {
        for len in 0..FRAME_LEN {
            let bytes = [&PACKET[..], &[0xff], &PACKET[..len]].concat();
            let run = decode(&bytes);
            assert_eq!(run.frames.len(), 1);
            assert_eq!(run.skipped_bytes, 1);
            assert_eq!(run.trailing_bytes, len);
            assert_eq!(run.crc_errors, 0);
        }
    }
}
