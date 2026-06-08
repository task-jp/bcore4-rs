//! eRPC FramedTransport のフレーミング層。
//!
//! 1 メッセージは 4byte ヘッダ + 本体。すべてリトルエンディアン。
//! `[ size_lo ][ size_hi ][ crc_lo ][ crc_hi ][ body... ]`
//! - `size` = 本体バイト数（ヘッダを含まない）
//! - `crc`  = 本体のみに対する CRC-16
//!
//! CRC-16 は eRPC 既定: 多項式 `0x1021`（MSB first）、初期値 `0xEF4A`、
//! 入出力リフレクションなし。出典: Seeed_Arduino_rpcUnified `erpc_crc16.cpp`。

/// CRC-16 初期値（eRPC 既定）。空入力の CRC はこの値になる。
pub const CRC_SEED: u16 = 0xEF4A;

/// フレームヘッダ長（バイト）。
pub const HEADER_LEN: usize = 4;

/// eRPC の CRC-16 を計算する（多項式 0x1021 / seed 0xEF4A / MSB first）。
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = CRC_SEED;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if crc & 0x8000 != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// フレーミングのエラー。
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum FrameError {
    #[error("output buffer too small: need {need}, have {have}")]
    BufferTooSmall { need: usize, have: usize },
    #[error("frame body too large for 16-bit length: {0}")]
    BodyTooLarge(usize),
    #[error("frame header too short")]
    HeaderTooShort,
    #[error("CRC mismatch: header {header:#06x}, computed {computed:#06x}")]
    CrcMismatch { header: u16, computed: u16 },
    /// バッファにフレーム全体がまだ揃っていない（UART のストリーム読取で発生）。
    /// より多くのバイトを受信してから再試行する。
    #[error("frame incomplete: more bytes needed")]
    Incomplete,
}

/// 本体 `body` をフレーム化して `out` に書き込み、総バイト数を返す。
pub fn write_frame(body: &[u8], out: &mut [u8]) -> Result<usize, FrameError> {
    if body.len() > u16::MAX as usize {
        return Err(FrameError::BodyTooLarge(body.len()));
    }
    let total = HEADER_LEN + body.len();
    if out.len() < total {
        return Err(FrameError::BufferTooSmall {
            need: total,
            have: out.len(),
        });
    }
    let size = body.len() as u16;
    let crc = crc16(body);
    out[0..2].copy_from_slice(&size.to_le_bytes());
    out[2..4].copy_from_slice(&crc.to_le_bytes());
    out[HEADER_LEN..total].copy_from_slice(body);
    Ok(total)
}

/// ヘッダ 4byte を解析して `(本体長, crc)` を返す。
pub fn parse_header(hdr: &[u8]) -> Result<(u16, u16), FrameError> {
    if hdr.len() < HEADER_LEN {
        return Err(FrameError::HeaderTooShort);
    }
    let size = u16::from_le_bytes([hdr[0], hdr[1]]);
    let crc = u16::from_le_bytes([hdr[2], hdr[3]]);
    Ok((size, crc))
}

/// 受信した本体がヘッダの CRC と一致するか検証する。
pub fn check_body(body: &[u8], header_crc: u16) -> Result<(), FrameError> {
    let computed = crc16(body);
    if computed == header_crc {
        Ok(())
    } else {
        Err(FrameError::CrcMismatch {
            header: header_crc,
            computed,
        })
    }
}

/// `buf` の先頭にある 1 フレームを解析し、`(本体スライス, 消費バイト数)` を返す。
///
/// CRC を検証し、本体（コーデックメッセージ）と「このフレームが消費したバイト数」を
/// 返す。UART などのストリーム読取では複数フレームが連結して届くため、呼び出し側は
/// 返った消費バイト数だけバッファを進めて次のフレームを読む。
/// フレーム全体がまだ届いていなければ [`FrameError::Incomplete`] を返す
/// （バッファを保持したまま追加受信して再試行する）。
pub fn read_frame(buf: &[u8]) -> Result<(&[u8], usize), FrameError> {
    if buf.len() < HEADER_LEN {
        return Err(FrameError::Incomplete);
    }
    let (size, crc) = parse_header(&buf[..HEADER_LEN])?;
    let total = HEADER_LEN + size as usize;
    if buf.len() < total {
        return Err(FrameError::Incomplete);
    }
    let body = &buf[HEADER_LEN..total];
    check_body(body, crc)?;
    Ok((body, total))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_crc_is_seed() {
        // ループが回らないため、空入力の CRC は初期値そのもの。
        assert_eq!(crc16(&[]), CRC_SEED);
    }

    #[test]
    fn crc_changes_with_input() {
        // 入力が変われば CRC も変わる（恒等関数になっていないこと）。
        assert_ne!(crc16(&[0x00]), CRC_SEED);
        assert_ne!(crc16(&[0x00]), crc16(&[0x01]));
    }

    #[test]
    fn crc_known_vectors() {
        // eRPC の u32 実装と等価であることを確認済みの回帰値
        // （seed 0xEF4A / poly 0x1021 / MSB first）。
        assert_eq!(crc16(&[0x00]), 0x46C1);
        assert_eq!(crc16(&[0x01, 0x02, 0x03, 0x04]), 0x876B);
    }

    #[test]
    fn frame_roundtrip() {
        let body = [0xDE, 0xAD, 0xBE, 0xEF];
        let mut buf = [0u8; 32];
        let n = write_frame(&body, &mut buf).unwrap();
        assert_eq!(n, HEADER_LEN + body.len());

        // ヘッダの size は本体長、crc は本体の CRC。
        let (size, crc) = parse_header(&buf[..HEADER_LEN]).unwrap();
        assert_eq!(size as usize, body.len());
        assert_eq!(crc, crc16(&body));

        // 本体検証 OK。
        let parsed_body = &buf[HEADER_LEN..n];
        assert_eq!(parsed_body, &body);
        check_body(parsed_body, crc).unwrap();
    }

    #[test]
    fn frame_header_layout_is_little_endian() {
        // 本体長 0x0102 が size_lo=0x02, size_hi=0x01 で並ぶこと。
        let body = [0u8; 0x0102];
        let mut buf = [0u8; 0x0102 + HEADER_LEN];
        write_frame(&body, &mut buf).unwrap();
        assert_eq!(buf[0], 0x02);
        assert_eq!(buf[1], 0x01);
    }

    #[test]
    fn buffer_too_small_errors() {
        let body = [1, 2, 3, 4, 5];
        let mut buf = [0u8; 4];
        assert!(matches!(
            write_frame(&body, &mut buf),
            Err(FrameError::BufferTooSmall { .. })
        ));
    }

    #[test]
    fn crc_mismatch_detected() {
        let body = [1, 2, 3];
        let bad = crc16(&body) ^ 0x0001;
        assert!(matches!(
            check_body(&body, bad),
            Err(FrameError::CrcMismatch { .. })
        ));
    }

    #[test]
    fn read_frame_roundtrips_write_frame() {
        let body = [0x10, 0x20, 0x30];
        let mut buf = [0u8; 32];
        let n = write_frame(&body, &mut buf).unwrap();

        let (read_body, consumed) = read_frame(&buf[..n]).unwrap();
        assert_eq!(read_body, &body);
        assert_eq!(consumed, n);
    }

    #[test]
    fn read_frame_consumes_only_one_of_concatenated_frames() {
        // UART では複数フレームが連結して届く。1 フレーム分だけ消費し、
        // 残りは次の read_frame で読めること。
        let a = [0xAA, 0xBB];
        let b = [0xCC];
        let mut buf = [0u8; 32];
        let n1 = write_frame(&a, &mut buf).unwrap();
        let n2 = write_frame(&b, &mut buf[n1..]).unwrap();
        let total = n1 + n2;

        let (body1, consumed1) = read_frame(&buf[..total]).unwrap();
        assert_eq!(body1, &a);
        assert_eq!(consumed1, n1);

        let (body2, consumed2) = read_frame(&buf[consumed1..total]).unwrap();
        assert_eq!(body2, &b);
        assert_eq!(consumed2, n2);
    }

    #[test]
    fn read_frame_reports_incomplete() {
        let body = [0x01, 0x02, 0x03, 0x04];
        let mut buf = [0u8; 32];
        let n = write_frame(&body, &mut buf).unwrap();

        // ヘッダ未満。
        assert_eq!(read_frame(&buf[..2]), Err(FrameError::Incomplete));
        // ヘッダはあるが本体が途中まで。
        assert_eq!(read_frame(&buf[..n - 1]), Err(FrameError::Incomplete));
        // 全部揃えば読める。
        assert!(read_frame(&buf[..n]).is_ok());
    }

    #[test]
    fn read_frame_detects_corrupt_body() {
        let body = [0x01, 0x02, 0x03];
        let mut buf = [0u8; 32];
        let n = write_frame(&body, &mut buf).unwrap();
        // 本体を 1bit 壊すと CRC が合わない。
        buf[HEADER_LEN] ^= 0x01;
        assert!(matches!(
            read_frame(&buf[..n]),
            Err(FrameError::CrcMismatch { .. })
        ));
    }
}
