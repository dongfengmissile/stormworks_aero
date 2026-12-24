//! Marks carried at the end of a vehicle's binary data, so they travel wherever the game sends the
//! vehicle: a multiplayer client's spawn request to the host, the host's workbench copy back to a
//! client (knowledge/vehicle-binary-spawn.md). The game never reads past its own last field and
//! checks no sizes, so a game without the plugin ignores the trailer.
//!
//! One section per plugin, each followed by its footer, so two plugins' sections chain at the end:
//! `[attr u8 len + bytes][u16 bodies]{[u32 parts]{[u16 len + text]}}` then
//! `[u32 section len][u32 crc32 of the section][MAGIC]`.

pub const MAGIC: [u8; 8] = *b"SWMARKS1";
const FOOTER: usize = 16;
/// Sections looked at from the end, at most.
const MAX_SECTIONS: usize = 8;

/// The section for `attr`: each body's parts' mark text, in the order the game writes them ("" for none).
pub fn encode(attr: &str, bodies: &[Vec<String>]) -> Vec<u8> {
    let mut out = Vec::new();
    let attr = &attr.as_bytes()[..attr.len().min(255)];
    out.push(attr.len() as u8);
    out.extend_from_slice(attr);
    out.extend_from_slice(&(bodies.len().min(u16::MAX as usize) as u16).to_le_bytes());
    for parts in bodies.iter().take(u16::MAX as usize) {
        out.extend_from_slice(&(parts.len() as u32).to_le_bytes());
        for text in parts {
            // Longer text would not load from XML either (0x2000 chars); dropped rather than cut.
            let t = if text.len() <= 0x2000 { text.as_bytes() } else { &[] };
            out.extend_from_slice(&(t.len() as u16).to_le_bytes());
            out.extend_from_slice(t);
        }
    }
    let crc = crc32(&out);
    let len = out.len() as u32;
    out.extend_from_slice(&len.to_le_bytes());
    out.extend_from_slice(&crc.to_le_bytes());
    out.extend_from_slice(&MAGIC);
    out
}

/// `attr`'s marks from the end of a vehicle's data. None: no trailer for `attr` (a game or plugin
/// version without it, or damaged data).
pub fn find(data: &[u8], attr: &str) -> Option<Vec<Vec<String>>> {
    let mut end = data.len();
    for _ in 0..MAX_SECTIONS {
        if end < FOOTER || data[end - 8..end] != MAGIC {
            return None;
        }
        let len = u32::from_le_bytes(data[end - 16..end - 12].try_into().ok()?) as usize;
        let crc = u32::from_le_bytes(data[end - 12..end - 8].try_into().ok()?);
        let start = (end - FOOTER).checked_sub(len)?;
        let section = &data[start..end - FOOTER];
        if crc32(section) != crc {
            return None;
        }
        let mut r = Reader(section);
        let n = r.u8()? as usize;
        let name = r.take(n)?;
        if name == attr.as_bytes() {
            return parse_bodies(&mut r);
        }
        end = start;
    }
    None
}

fn parse_bodies(r: &mut Reader) -> Option<Vec<Vec<String>>> {
    let n = r.u16()? as usize;
    let mut bodies = Vec::with_capacity(n.min(1024));
    for _ in 0..n {
        let k = r.u32()? as usize;
        // Every part takes at least two bytes: a count beyond what is left is damage.
        if k > r.0.len() / 2 {
            return None;
        }
        let mut parts = Vec::with_capacity(k);
        for _ in 0..k {
            let len = r.u16()? as usize;
            parts.push(String::from_utf8(r.take(len)?.to_vec()).ok()?);
        }
        bodies.push(parts);
    }
    r.0.is_empty().then_some(bodies)
}

struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        if n > self.0.len() {
            return None;
        }
        let (a, b) = self.0.split_at(n);
        self.0 = b;
        Some(a)
    }
    fn u8(&mut self) -> Option<u8> {
        Some(self.take(1)?[0])
    }
    fn u16(&mut self) -> Option<u16> {
        Some(u16::from_le_bytes(self.take(2)?.try_into().ok()?))
    }
    fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
}

/// CRC-32 (IEEE), bitwise: trailers are small.
fn crc32(bytes: &[u8]) -> u32 {
    let mut c = !0u32;
    for &b in bytes {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 { (c >> 1) ^ 0xEDB8_8320 } else { c >> 1 };
        }
    }
    !c
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bodies() -> Vec<Vec<String>> {
        vec![vec!["w fm:on".into(), "".into(), "r:pitch".into()], vec![], vec!["".into()]]
    }

    #[test]
    fn crc_matches_the_standard() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn round_trips_after_the_game_data() {
        let mut data = b"vehicle data the game wrote".to_vec();
        data.extend(encode("aero", &bodies()));
        assert_eq!(find(&data, "aero"), Some(bodies()));
        assert_eq!(find(&data, "mech"), None);
    }

    #[test]
    fn two_plugins_chain() {
        let mech = vec![vec!["j:1".to_string()]];
        let mut data = b"game".to_vec();
        data.extend(encode("mech", &mech));
        data.extend(encode("aero", &bodies()));
        assert_eq!(find(&data, "aero"), Some(bodies()));
        assert_eq!(find(&data, "mech"), Some(mech));
    }

    #[test]
    fn no_marks_is_still_an_answer() {
        let data = encode("aero", &[vec![String::new(); 4]]);
        assert_eq!(find(&data, "aero"), Some(vec![vec![String::new(); 4]]));
    }

    #[test]
    fn plain_or_damaged_data_gives_nothing() {
        assert_eq!(find(b"", "aero"), None);
        assert_eq!(find(&[0u8; 64], "aero"), None);
        let mut data = b"game".to_vec();
        data.extend(encode("aero", &bodies()));
        let i = data.len() - 20;
        data[i] ^= 1;
        assert_eq!(find(&data, "aero"), None);
        // A footer whose length reaches before the data.
        let mut bad = vec![0u8; 4];
        bad.extend_from_slice(&1000u32.to_le_bytes());
        bad.extend_from_slice(&0u32.to_le_bytes());
        bad.extend_from_slice(&MAGIC);
        assert_eq!(find(&bad, "aero"), None);
    }
}
