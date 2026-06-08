//! eRPC basic codec のメッセージ符号化。
//!
//! メッセージ本体は 8byte のコーデックヘッダで始まる:
//! - word0 (u32 LE) = `(version<<24) | (service<<16) | (request<<8) | type`
//! - word1 (u32 LE) = sequence
//!
//! スカラは生のリトルエンディアン（タグ・パディングなし）。`bool` は 1byte。
//! enum は i32。`binary`/string/list は `u32 LE` 長 + 生バイト。固定長配列は
//! 長さ前置なしで要素を並べる。`@nullable` は 1byte のヌルフラグを前置する。
//! 出典: Seeed_Arduino_rpcUnified `erpc_basic_codec.cpp`。

/// basic codec のバージョン。
pub const CODEC_VERSION: u8 = 1;

/// コーデックヘッダ長（バイト）。
pub const HEADER_LEN: usize = 8;

/// eRPC のメッセージ種別。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum MsgType {
    /// 応答を要求する呼び出し。
    Invocation = 0,
    /// 応答不要の呼び出し。
    Oneway = 1,
    /// 応答。
    Reply = 2,
    /// 通知。
    Notification = 3,
}

impl MsgType {
    fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Invocation),
            1 => Some(Self::Oneway),
            2 => Some(Self::Reply),
            3 => Some(Self::Notification),
            _ => None,
        }
    }
}

/// コーデックのエラー。
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum CodecError {
    #[error("output buffer overflow")]
    Overflow,
    #[error("unexpected end of data")]
    UnexpectedEof,
    #[error("unsupported codec version: {0}")]
    BadVersion(u8),
    #[error("invalid message type: {0}")]
    BadMsgType(u8),
}

/// メッセージヘッダ（8byte）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MsgHeader {
    pub msg_type: MsgType,
    pub service: u8,
    pub request: u8,
    pub sequence: u32,
}

impl MsgHeader {
    /// 8byte へ符号化する。
    pub fn encode(&self) -> [u8; HEADER_LEN] {
        let word0: u32 = ((CODEC_VERSION as u32) << 24)
            | ((self.service as u32) << 16)
            | ((self.request as u32) << 8)
            | (self.msg_type as u32);
        let mut out = [0u8; HEADER_LEN];
        out[0..4].copy_from_slice(&word0.to_le_bytes());
        out[4..8].copy_from_slice(&self.sequence.to_le_bytes());
        out
    }

    /// 8byte から復号する。
    pub fn decode(data: &[u8]) -> Result<Self, CodecError> {
        if data.len() < HEADER_LEN {
            return Err(CodecError::UnexpectedEof);
        }
        let word0 = u32::from_le_bytes([data[0], data[1], data[2], data[3]]);
        let sequence = u32::from_le_bytes([data[4], data[5], data[6], data[7]]);
        let version = ((word0 >> 24) & 0xFF) as u8;
        if version != CODEC_VERSION {
            return Err(CodecError::BadVersion(version));
        }
        let service = ((word0 >> 16) & 0xFF) as u8;
        let request = ((word0 >> 8) & 0xFF) as u8;
        let type_byte = (word0 & 0xFF) as u8;
        let msg_type = MsgType::from_u8(type_byte).ok_or(CodecError::BadMsgType(type_byte))?;
        Ok(Self {
            msg_type,
            service,
            request,
            sequence,
        })
    }
}

/// 固定バッファへ書き込むメッセージライター。
pub struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> Writer<'a> {
    /// バッファ先頭からヘッダを書いてライターを作る。
    pub fn new(buf: &'a mut [u8], header: &MsgHeader) -> Result<Self, CodecError> {
        let mut w = Self { buf, pos: 0 };
        w.write_bytes(&header.encode())?;
        Ok(w)
    }

    /// これまでに書いたバイト数。
    pub fn position(&self) -> usize {
        self.pos
    }

    fn write_bytes(&mut self, data: &[u8]) -> Result<(), CodecError> {
        let end = self.pos + data.len();
        if end > self.buf.len() {
            return Err(CodecError::Overflow);
        }
        self.buf[self.pos..end].copy_from_slice(data);
        self.pos = end;
        Ok(())
    }

    pub fn write_u8(&mut self, v: u8) -> Result<(), CodecError> {
        self.write_bytes(&[v])
    }

    pub fn write_bool(&mut self, v: bool) -> Result<(), CodecError> {
        self.write_u8(v as u8)
    }

    pub fn write_u16(&mut self, v: u16) -> Result<(), CodecError> {
        self.write_bytes(&v.to_le_bytes())
    }

    pub fn write_u32(&mut self, v: u32) -> Result<(), CodecError> {
        self.write_bytes(&v.to_le_bytes())
    }

    /// enum は i32 として符号化する。
    pub fn write_i32(&mut self, v: i32) -> Result<(), CodecError> {
        self.write_bytes(&v.to_le_bytes())
    }

    /// 固定長配列（長さ前置なし）。
    pub fn write_fixed(&mut self, data: &[u8]) -> Result<(), CodecError> {
        self.write_bytes(data)
    }

    /// `binary`/string: `u32 LE` 長 + 生バイト。
    pub fn write_binary(&mut self, data: &[u8]) -> Result<(), CodecError> {
        self.write_u32(data.len() as u32)?;
        self.write_bytes(data)
    }

    /// `@nullable` のヌルフラグ（1=null, 0=not null）。
    pub fn write_null_flag(&mut self, is_null: bool) -> Result<(), CodecError> {
        self.write_u8(is_null as u8)
    }
}

/// メッセージリーダー（ヘッダ後の本体を読む）。
pub struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    /// ヘッダを読み飛ばした位置からリーダーを作り、ヘッダも返す。
    pub fn new(buf: &'a [u8]) -> Result<(MsgHeader, Self), CodecError> {
        let header = MsgHeader::decode(buf)?;
        Ok((header, Self { buf, pos: HEADER_LEN }))
    }

    fn read_bytes(&mut self, n: usize) -> Result<&'a [u8], CodecError> {
        let end = self.pos + n;
        if end > self.buf.len() {
            return Err(CodecError::UnexpectedEof);
        }
        let s = &self.buf[self.pos..end];
        self.pos = end;
        Ok(s)
    }

    pub fn read_u8(&mut self) -> Result<u8, CodecError> {
        Ok(self.read_bytes(1)?[0])
    }

    pub fn read_bool(&mut self) -> Result<bool, CodecError> {
        Ok(self.read_u8()? != 0)
    }

    pub fn read_u16(&mut self) -> Result<u16, CodecError> {
        let b = self.read_bytes(2)?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    }

    pub fn read_u32(&mut self) -> Result<u32, CodecError> {
        let b = self.read_bytes(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    pub fn read_i32(&mut self) -> Result<i32, CodecError> {
        let b = self.read_bytes(4)?;
        Ok(i32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    /// `binary`/string: `u32 LE` 長 + 生バイトを読む。
    pub fn read_binary(&mut self) -> Result<&'a [u8], CodecError> {
        let len = self.read_u32()? as usize;
        self.read_bytes(len)
    }

    /// 固定長配列を読む。
    pub fn read_fixed(&mut self, n: usize) -> Result<&'a [u8], CodecError> {
        self.read_bytes(n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_layout_matches_spec() {
        // type=Invocation(0), service=11, request=14, seq=1
        let h = MsgHeader {
            msg_type: MsgType::Invocation,
            service: 11,
            request: 14,
            sequence: 1,
        };
        let bytes = h.encode();
        // word0 LE: TT RR SS 01
        assert_eq!(bytes[0], 0x00); // type
        assert_eq!(bytes[1], 14); // request
        assert_eq!(bytes[2], 11); // service
        assert_eq!(bytes[3], 0x01); // version
                                    // word1 LE: sequence
        assert_eq!(&bytes[4..8], &[0x01, 0x00, 0x00, 0x00]);
    }

    #[test]
    fn header_roundtrip() {
        let h = MsgHeader {
            msg_type: MsgType::Reply,
            service: 13,
            request: 3,
            sequence: 0x12345678,
        };
        let bytes = h.encode();
        let decoded = MsgHeader::decode(&bytes).unwrap();
        assert_eq!(decoded, h);
    }

    #[test]
    fn writer_encodes_scalars_and_binary() {
        let h = MsgHeader {
            msg_type: MsgType::Invocation,
            service: 11,
            request: 14,
            sequence: 7,
        };
        let mut buf = [0u8; 64];
        let mut w = Writer::new(&mut buf, &h).unwrap();
        w.write_u8(0xAB).unwrap();
        w.write_u16(0x1234).unwrap();
        w.write_i32(2).unwrap();
        w.write_binary(&[0x01, 0x80]).unwrap();
        let n = w.position();

        // ヘッダ(8) + u8(1) + u16(2) + i32(4) + binary(4+2) = 21
        assert_eq!(n, 21);
        assert_eq!(buf[8], 0xAB);
        assert_eq!(&buf[9..11], &[0x34, 0x12]); // u16 LE
        assert_eq!(&buf[11..15], &[0x02, 0x00, 0x00, 0x00]); // i32 LE
        assert_eq!(&buf[15..19], &[0x02, 0x00, 0x00, 0x00]); // binary len LE
        assert_eq!(&buf[19..21], &[0x01, 0x80]); // binary data
    }

    #[test]
    fn reader_mirrors_writer() {
        let h = MsgHeader {
            msg_type: MsgType::Invocation,
            service: 5,
            request: 1,
            sequence: 42,
        };
        let mut buf = [0u8; 64];
        let n = {
            let mut w = Writer::new(&mut buf, &h).unwrap();
            w.write_u8(9).unwrap();
            w.write_u16(0xBEEF).unwrap();
            w.write_binary(&[1, 2, 3]).unwrap();
            w.position()
        };
        let (header, mut r) = Reader::new(&buf[..n]).unwrap();
        assert_eq!(header, h);
        assert_eq!(r.read_u8().unwrap(), 9);
        assert_eq!(r.read_u16().unwrap(), 0xBEEF);
        assert_eq!(r.read_binary().unwrap(), &[1, 2, 3]);
    }

    #[test]
    fn overflow_is_reported() {
        let h = MsgHeader {
            msg_type: MsgType::Invocation,
            service: 1,
            request: 1,
            sequence: 0,
        };
        let mut buf = [0u8; 9];
        let mut w = Writer::new(&mut buf, &h).unwrap();
        w.write_u8(1).unwrap();
        assert_eq!(w.write_u16(0), Err(CodecError::Overflow));
    }
}
