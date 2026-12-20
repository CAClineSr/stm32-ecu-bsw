//! Minimal, zero-dependency, zero-`unsafe` `#![no_std]` LZ4 block compressor & decompressor
//! tailored for short telemetry / `.clog` chunks (up to 512 bytes raw -> <= 192 bytes wire).
//!
//! Uses the standard **LZ4 Block Format** (token byte `[lit_len:4 | match_len-4:4]`,
//! optional length extension bytes, literals, 16-bit LE back-reference offset).

/// Minimum match length defined by the LZ4 block format.
const MIN_MATCH: usize = 4;
/// Last 5 bytes of any non-empty LZ4 block must be literals per spec.
const MFLIMIT: usize = 12;
const LAST_LITERALS: usize = 5;
/// 256-bucket hash head + 512-entry chain (1.5 KiB transient stack, supports up to 512 B chunks).
const HASH_BITS: usize = 8;
const HASH_SIZE: usize = 1 << HASH_BITS;
const MAX_CHAIN_WINDOW: usize = 512;
const MAX_CHAIN_PROBES: usize = 8;

/// Errors returned by [`decompress_block`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Lz4Error {
    /// Compressed input ended unexpectedly or contained an invalid offset.
    CorruptStream,
    /// Provided output buffer was too small for the decompressed payload.
    OutputOverflow,
}

#[inline]
fn hash4(src: &[u8], pos: usize) -> usize {
    let v = u32::from_le_bytes([src[pos], src[pos + 1], src[pos + 2], src[pos + 3]]);
    ((v.wrapping_mul(2654435761)) >> (32 - HASH_BITS)) as usize
}

#[inline]
fn write_ext_len(out: &mut [u8], o: &mut usize, mut extra: usize) -> Option<()> {
    while extra >= 255 {
        if *o >= out.len() {
            return None;
        }
        out[*o] = 255;
        *o += 1;
        extra -= 255;
    }
    if *o >= out.len() {
        return None;
    }
    out[*o] = extra as u8;
    *o += 1;
    Some(())
}

/// Compresses `src` into `dst` using standard LZ4 block format with a short hash chain.
///
/// Returns `Some(written_len)` if the compressed output fits within `dst`,
/// or `None` if `dst` is too small.
pub fn compress_block(src: &[u8], dst: &mut [u8]) -> Option<usize> {
    if src.is_empty() {
        return Some(0);
    }

    let mut head = [u16::MAX; HASH_SIZE];
    let mut prev = [u16::MAX; MAX_CHAIN_WINDOW];
    let mut ip: usize = 0;
    let mut anchor: usize = 0;
    let mut op: usize = 0;

    let limit = src.len().saturating_sub(MFLIMIT);
    let match_limit = src.len().saturating_sub(LAST_LITERALS);

    while ip < limit {
        let h = hash4(src, ip);
        let mut cand = head[h];
        if ip < MAX_CHAIN_WINDOW {
            prev[ip] = cand;
        }
        head[h] = ip as u16;

        let mut best_cand: usize = 0;
        let mut best_len: usize = 0;
        let mut probes = 0;
        while cand != u16::MAX && probes < MAX_CHAIN_PROBES {
            let c = cand as usize;
            if ip > c && (ip - c) <= 0xFFFF && src[c..c + 4] == src[ip..ip + 4] {
                let mut mlen = MIN_MATCH;
                while ip + mlen < match_limit && src[c + mlen] == src[ip + mlen] {
                    mlen += 1;
                }
                if mlen > best_len {
                    best_len = mlen;
                    best_cand = c;
                }
            }
            cand = if c < MAX_CHAIN_WINDOW {
                prev[c]
            } else {
                u16::MAX
            };
            probes += 1;
        }

        if best_len >= MIN_MATCH {
            let lit_len = ip - anchor;
            let token_pos = op;
            if op >= dst.len() {
                return None;
            }
            op += 1;

            let lit_nibble = lit_len.min(15) as u8;
            let match_extra = best_len - MIN_MATCH;
            let match_nibble = match_extra.min(15) as u8;
            dst[token_pos] = (lit_nibble << 4) | match_nibble;

            if lit_len >= 15 {
                write_ext_len(dst, &mut op, lit_len - 15)?;
            }
            if op + lit_len > dst.len() {
                return None;
            }
            dst[op..op + lit_len].copy_from_slice(&src[anchor..anchor + lit_len]);
            op += lit_len;

            let offset = (ip - best_cand) as u16;
            if op + 2 > dst.len() {
                return None;
            }
            let off_bytes = offset.to_le_bytes();
            dst[op] = off_bytes[0];
            dst[op + 1] = off_bytes[1];
            op += 2;

            if match_extra >= 15 {
                write_ext_len(dst, &mut op, match_extra - 15)?;
            }

            let next_ip = ip + best_len;
            let index_end = next_ip.min(limit);
            let mut p = ip + 1;
            while p < index_end {
                let ph = hash4(src, p);
                if p < MAX_CHAIN_WINDOW {
                    prev[p] = head[ph];
                }
                head[ph] = p as u16;
                p += 1;
            }

            ip = next_ip;
            anchor = ip;
        } else {
            ip += 1;
        }
    }

    let last_lits = src.len() - anchor;
    if op >= dst.len() {
        return None;
    }
    dst[op] = (last_lits.min(15) as u8) << 4;
    op += 1;
    if last_lits >= 15 {
        write_ext_len(dst, &mut op, last_lits - 15)?;
    }
    if op + last_lits > dst.len() {
        return None;
    }
    dst[op..op + last_lits].copy_from_slice(&src[anchor..]);
    op += last_lits;

    Some(op)
}

/// Decompresses a standard LZ4 block `src` into `dst`.
pub fn decompress_block(src: &[u8], dst: &mut [u8]) -> Result<usize, Lz4Error> {
    if src.is_empty() {
        return Ok(0);
    }

    let mut ip: usize = 0;
    let mut op: usize = 0;

    while ip < src.len() {
        let token = src[ip];
        ip += 1;

        let mut lit_len = (token >> 4) as usize;
        if lit_len == 15 {
            loop {
                let b = *src.get(ip).ok_or(Lz4Error::CorruptStream)?;
                ip += 1;
                lit_len = lit_len.saturating_add(b as usize);
                if b != 255 {
                    break;
                }
            }
        }
        if ip + lit_len > src.len() {
            return Err(Lz4Error::CorruptStream);
        }
        if op + lit_len > dst.len() {
            return Err(Lz4Error::OutputOverflow);
        }
        dst[op..op + lit_len].copy_from_slice(&src[ip..ip + lit_len]);
        ip += lit_len;
        op += lit_len;

        if ip == src.len() {
            break;
        }

        if ip + 2 > src.len() {
            return Err(Lz4Error::CorruptStream);
        }
        let offset = u16::from_le_bytes([src[ip], src[ip + 1]]) as usize;
        ip += 2;
        if offset == 0 || offset > op {
            return Err(Lz4Error::CorruptStream);
        }

        let mut match_len = ((token & 0x0F) as usize) + MIN_MATCH;
        if (token & 0x0F) == 15 {
            loop {
                let b = *src.get(ip).ok_or(Lz4Error::CorruptStream)?;
                ip += 1;
                match_len = match_len.saturating_add(b as usize);
                if b != 255 {
                    break;
                }
            }
        }
        if op + match_len > dst.len() {
            return Err(Lz4Error::OutputOverflow);
        }
        let mut src_pos = op - offset;
        for _ in 0..match_len {
            dst[op] = dst[src_pos];
            op += 1;
            src_pos += 1;
        }
    }

    Ok(op)
}
