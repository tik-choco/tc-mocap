//! Bounded ZIP reader. Archive names are never used as filesystem destinations.
use super::{Failure, Result};
use std::collections::BTreeMap;

const MIB: usize = 1024 * 1024;
pub(super) const MAX_ARCHIVE: u64 = 256 * MIB as u64;
const MAX_ENTRY: usize = 160 * MIB;

pub(super) fn safe_name(name: &str) -> bool {
    !name.is_empty()
        && !name.starts_with('/')
        && !name
            .chars()
            .any(|c| c == '\\' || c == ':' || c.is_control())
        && name
            .trim_end_matches('/')
            .split('/')
            .all(|p| !p.is_empty() && p != "." && p != "..")
}

fn u16_at(bytes: &[u8], offset: usize) -> Result<u16> {
    let b = bytes.get(offset..offset + 2).ok_or(Failure::ZipInvalid)?;
    Ok(u16::from_le_bytes([b[0], b[1]]))
}
fn u32_at(bytes: &[u8], offset: usize) -> Result<u32> {
    let b = bytes.get(offset..offset + 4).ok_or(Failure::ZipInvalid)?;
    Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

struct Entry {
    method: u16,
    crc: u32,
    size: usize,
    data: std::ops::Range<usize>,
}
pub(super) struct Zip<'a> {
    bytes: &'a [u8],
    entries: BTreeMap<String, Entry>,
}
impl<'a> Zip<'a> {
    pub fn read(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() < 22 || bytes.len() as u64 > MAX_ARCHIVE {
            return Err(Failure::ZipInvalid);
        }
        let end = (bytes.len().saturating_sub(22 + 65535)..=bytes.len() - 22)
            .rev()
            .find(|&p| {
                u32_at(bytes, p) == Ok(0x06054b50)
                    && u16_at(bytes, p + 20).is_ok_and(|n| p + 22 + n as usize == bytes.len())
            })
            .ok_or(Failure::ZipInvalid)?;
        let count = u16_at(bytes, end + 10)?;
        let length = u32_at(bytes, end + 12)? as usize;
        let start = u32_at(bytes, end + 16)? as usize;
        if u16_at(bytes, end + 4)? != 0
            || u16_at(bytes, end + 6)? != 0
            || u16_at(bytes, end + 8)? != count
            || count == u16::MAX
            || count > 10000
            || start == u32::MAX as usize
            || length == u32::MAX as usize
            || start.checked_add(length) != Some(end)
        {
            return Err(Failure::ZipInvalid);
        }
        let mut entries = BTreeMap::new();
        let mut pos = start;
        let mut total = 0_u64;
        let mut regions = Vec::new();
        for _ in 0..count {
            if pos + 46 > end || u32_at(bytes, pos)? != 0x02014b50 {
                return Err(Failure::ZipInvalid);
            }
            let flags = u16_at(bytes, pos + 8)?;
            let method = u16_at(bytes, pos + 10)?;
            let crc = u32_at(bytes, pos + 16)?;
            let compressed = u32_at(bytes, pos + 20)? as usize;
            let size = u32_at(bytes, pos + 24)? as usize;
            let name_len = u16_at(bytes, pos + 28)? as usize;
            let next = pos
                + 46
                + name_len
                + u16_at(bytes, pos + 30)? as usize
                + u16_at(bytes, pos + 32)? as usize;
            let offset = u32_at(bytes, pos + 42)? as usize;
            if next > end {
                return Err(Failure::ZipInvalid);
            }
            let name_bytes = &bytes[pos + 46..pos + 46 + name_len];
            let name = std::str::from_utf8(name_bytes).map_err(|_| Failure::ZipInvalid)?;
            let unix_type = (u32_at(bytes, pos + 38)? >> 16) & 0xf000;
            total += size as u64;
            if !safe_name(name)
                || entries.contains_key(name)
                || flags & 0x2041 != 0
                || ![0, 8].contains(&method)
                || u16_at(bytes, pos + 34)? != 0
                || ![0, 0x8000, 0x4000].contains(&unix_type)
                || size > MAX_ENTRY
                || total > 1024 * MIB as u64
                || (size > 0 && (compressed == 0 || size as u64 > compressed as u64 * 1000))
                || offset + 30 > start
                || u32_at(bytes, offset)? != 0x04034b50
            {
                return Err(Failure::ZipInvalid);
            }
            let local_name_len = u16_at(bytes, offset + 26)? as usize;
            let data = offset + 30 + local_name_len + u16_at(bytes, offset + 28)? as usize;
            let data_end = data.checked_add(compressed).ok_or(Failure::ZipInvalid)?;
            if data_end > start
                || u16_at(bytes, offset + 6)? != flags
                || u16_at(bytes, offset + 8)? != method
                || bytes.get(offset + 30..offset + 30 + local_name_len) != Some(name_bytes)
                || (flags & 8 == 0
                    && (u32_at(bytes, offset + 14)? != crc
                        || u32_at(bytes, offset + 18)? as usize != compressed
                        || u32_at(bytes, offset + 22)? as usize != size))
            {
                return Err(Failure::ZipInvalid);
            }
            regions.push(offset..data_end);
            entries.insert(
                name.to_owned(),
                Entry {
                    method,
                    crc,
                    size,
                    data: data..data_end,
                },
            );
            pos = next;
        }
        regions.sort_unstable_by_key(|r| r.start);
        if pos != end || regions.windows(2).any(|r| r[0].end > r[1].start) {
            return Err(Failure::ZipInvalid);
        }
        Ok(Self { bytes, entries })
    }
    pub fn extract(&self, name: &str, expected_size: u64) -> Result<Vec<u8>> {
        let entry = self.entries.get(name).ok_or(Failure::ZipInvalid)?;
        if name.ends_with('/') || entry.size as u64 != expected_size {
            return Err(Failure::ZipInvalid);
        }
        let packed = &self.bytes[entry.data.clone()];
        let output = if entry.method == 0 {
            packed.to_vec()
        } else {
            miniz_oxide::inflate::decompress_to_vec_with_limit(packed, entry.size.max(1))
                .map_err(|_| Failure::ZipInvalid)?
        };
        if output.len() != entry.size || crc32(&output) != entry.crc {
            return Err(Failure::ZipInvalid);
        }
        Ok(output)
    }
}

pub(super) fn crc32(bytes: &[u8]) -> u32 {
    const TABLE: [u32; 256] = {
        let mut table = [0; 256];
        let mut index = 0;
        while index < 256 {
            let mut crc = index as u32;
            let mut bit = 0;
            while bit < 8 {
                crc = (crc >> 1) ^ (0xedb88320 & 0_u32.wrapping_sub(crc & 1));
                bit += 1;
            }
            table[index] = crc;
            index += 1;
        }
        table
    };
    let mut crc = !0_u32;
    for &byte in bytes {
        crc = TABLE[((crc ^ byte as u32) & 0xff) as usize] ^ (crc >> 8);
    }
    !crc
}
