//! firmware → host で届く eRPC メッセージの分類と、コールバックへの応答生成。
//!
//! host → firmware は [`super::ble`] の Invocation で送る。逆方向の firmware → host は
//! 2 系統来る:
//!
//! - **Reply**: 自分が出した呼び出し（`ble_init`/`le_connect`/discovery など）への
//!   応答。戻り値はここから取る（`le_connect` の `conn_id`、discovery のハンドル等）。
//! - **Invocation（service 13 = [`service::BLE_CALLBACK`]）**: scan 結果・接続状態・
//!   GATT 通知/discovery 結果といった非同期イベントを firmware が host へ「呼び出して」
//!   通知してくるもの。eRPC のサーバ意味論上、**応答（Reply）を返さないと firmware の
//!   呼び出し側スレッドがブロックする**ため、必ず [`encode_reply`] で応答する。
//!
//! 本モジュールはフレームの分類と応答フレームの生成までを担う（仕様確定済み・
//! 実機不要でテスト可能）。コールバック**本体**（`T_LE_SCAN_INFO` 等）のバイト配置は
//! Realtek AmebaD BLE SDK の生 struct 依存で、別途実機/SDK での確定が必要。

use super::ble::{service, ErpcError};
use super::codec::{CodecError, MsgHeader, MsgType, Reader, Writer, HEADER_LEN as CODEC_HEADER};
use super::transport;

/// `T_APP_RESULT` の成功値。GAP/GATTC コールバックの戻り値に使う。
pub const APP_RESULT_SUCCESS: i32 = 0x0000;

/// 受信した 1 件の eRPC メッセージ（フレーム解除後のコーデックメッセージ）を分類した結果。
///
/// `body` はいずれもコーデックヘッダ（8byte）を除いた本体部分。Reply なら戻り値、
/// Callback なら引数列で、[`Reader`] で読み進める。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Incoming<'a> {
    /// 自分の呼び出しへの応答。`header.sequence` で送信側の呼び出しと対応づける。
    Reply { header: MsgHeader, body: &'a [u8] },
    /// firmware からのコールバック（service 13）。応答必須。
    Callback { header: MsgHeader, body: &'a [u8] },
    /// 上記以外（応答不要の Oneway や想定外サービスの Invocation/Notification）。
    Other { header: MsgHeader, body: &'a [u8] },
}

impl<'a> Incoming<'a> {
    /// このメッセージのヘッダ。
    pub fn header(&self) -> &MsgHeader {
        match self {
            Incoming::Reply { header, .. }
            | Incoming::Callback { header, .. }
            | Incoming::Other { header, .. } => header,
        }
    }

    /// コーデックヘッダ後の本体（戻り値／引数列）。
    pub fn body(&self) -> &'a [u8] {
        match self {
            Incoming::Reply { body, .. }
            | Incoming::Callback { body, .. }
            | Incoming::Other { body, .. } => body,
        }
    }
}

/// フレーム解除済みのコーデックメッセージ（8byte ヘッダ + 本体）を分類する。
///
/// - `Reply` → 自分の呼び出しへの応答。
/// - `Invocation` かつ service 13 → firmware コールバック（応答必須）。
/// - それ以外 → `Other`。
pub fn classify(codec_msg: &[u8]) -> Result<Incoming<'_>, CodecError> {
    // Reader::new がヘッダ長を検証する。本体はヘッダ直後から。
    let (header, _reader) = Reader::new(codec_msg)?;
    let body = &codec_msg[CODEC_HEADER..];
    let incoming = match (header.msg_type, header.service) {
        (MsgType::Reply, _) => Incoming::Reply { header, body },
        (MsgType::Invocation, service::BLE_CALLBACK) => Incoming::Callback { header, body },
        _ => Incoming::Other { header, body },
    };
    Ok(incoming)
}

/// 受信バッファの先頭から 1 フレームを取り出して分類し、`(分類結果, 消費バイト数)` を返す。
///
/// [`transport::read_frame`] でフレーム解除（CRC 検証）してから [`classify`] する。
/// フレームがまだ揃っていなければ `Err(ErpcError::Frame(FrameError::Incomplete))`。
/// 消費バイト数だけバッファを進めれば次のフレームを続けて読める。
pub fn read_message(buf: &[u8]) -> Result<(Incoming<'_>, usize), ErpcError> {
    let (codec_msg, consumed) = transport::read_frame(buf)?;
    let incoming = classify(codec_msg)?;
    Ok((incoming, consumed))
}

/// コールバック（service 13 への Invocation）に対する応答フレームを `out` に組み立て、
/// 総バイト数を返す。
///
/// 受け取った `request`（コールバック Invocation のヘッダ）と同じ service/request/sequence で
/// `msg_type = Reply` を返す。`return_bytes` はコールバックの戻り値を eRPC basic codec で
/// 符号化したバイト列（`T_APP_RESULT` を返すコールバックなら
/// [`encode_callback_result`] を使うのが簡単）。void を返すコールバックでは空でよい。
pub fn encode_reply(
    request: &MsgHeader,
    return_bytes: &[u8],
    out: &mut [u8],
) -> Result<usize, ErpcError> {
    let reply = MsgHeader {
        msg_type: MsgType::Reply,
        service: request.service,
        request: request.request,
        sequence: request.sequence,
    };
    // コーデックヘッダ(8) + 戻り値。bCore 用途では戻り値は数バイト。
    let mut scratch = [0u8; CODEC_HEADER + 32];
    let body_len = {
        let mut w = Writer::new(&mut scratch, &reply)?;
        w.write_fixed(return_bytes)?;
        w.position()
    };
    Ok(transport::write_frame(&scratch[..body_len], out)?)
}

/// `T_APP_RESULT`（i32）を返すコールバックへの応答フレームを組み立てる便宜関数。
///
/// GAP/GATTC コールバックは `T_APP_RESULT` を返す。正常時は [`APP_RESULT_SUCCESS`]。
pub fn encode_callback_result(
    request: &MsgHeader,
    result: i32,
    out: &mut [u8],
) -> Result<usize, ErpcError> {
    encode_reply(request, &result.to_le_bytes(), out)
}

#[cfg(test)]
mod tests {
    use super::super::ble::{self, func};
    use super::super::codec::MsgHeader;
    use super::*;

    /// テスト用に、指定ヘッダ + 本体のコーデックメッセージを 1 フレームへ組み立てる。
    fn frame(header: &MsgHeader, body: &[u8], out: &mut [u8]) -> usize {
        let mut codec = [0u8; 64];
        let n = {
            let mut w = Writer::new(&mut codec, header).unwrap();
            w.write_fixed(body).unwrap();
            w.position()
        };
        transport::write_frame(&codec[..n], out).unwrap()
    }

    #[test]
    fn classify_reply() {
        let h = MsgHeader {
            msg_type: MsgType::Reply,
            service: service::GAP_CONN,
            request: func::LE_CONNECT,
            sequence: 5,
        };
        // le_connect の戻り値（RPC_T_GAP_CAUSE 相当の i32）を本体に。
        let mut out = [0u8; 64];
        let n = frame(&h, &0i32.to_le_bytes(), &mut out);
        let (codec_msg, _consumed) = transport::read_frame(&out[..n]).unwrap();

        match classify(codec_msg).unwrap() {
            Incoming::Reply { header, body } => {
                assert_eq!(header, h);
                assert_eq!(body, &0i32.to_le_bytes());
            }
            other => panic!("expected Reply, got {other:?}"),
        }
    }

    #[test]
    fn classify_firmware_callback() {
        let h = MsgHeader {
            msg_type: MsgType::Invocation,
            service: service::BLE_CALLBACK,
            request: func::CB_GAP_CALLBACK,
            sequence: 9,
        };
        let mut out = [0u8; 64];
        let n = frame(&h, &[0xDE, 0xAD], &mut out);
        let (codec_msg, _) = transport::read_frame(&out[..n]).unwrap();

        match classify(codec_msg).unwrap() {
            Incoming::Callback { header, body } => {
                assert_eq!(header.service, service::BLE_CALLBACK);
                assert_eq!(header.request, func::CB_GAP_CALLBACK);
                assert_eq!(body, &[0xDE, 0xAD]);
            }
            other => panic!("expected Callback, got {other:?}"),
        }
    }

    #[test]
    fn classify_other_invocation_is_not_callback() {
        // service 13 以外への Invocation は Callback 扱いしない。
        let h = MsgHeader {
            msg_type: MsgType::Invocation,
            service: service::GATT_CLIENT,
            request: func::ATTR_WRITE,
            sequence: 1,
        };
        let mut out = [0u8; 64];
        let n = frame(&h, &[], &mut out);
        let (codec_msg, _) = transport::read_frame(&out[..n]).unwrap();
        assert!(matches!(classify(codec_msg).unwrap(), Incoming::Other { .. }));
    }

    #[test]
    fn read_message_classifies_and_reports_consumed() {
        let h = MsgHeader {
            msg_type: MsgType::Reply,
            service: service::BLE_HOST,
            request: func::BLE_INIT,
            sequence: 0,
        };
        // ble_init は bool を返す。
        let mut out = [0u8; 64];
        let n = frame(&h, &[0x01], &mut out);

        let (msg, consumed) = read_message(&out[..n]).unwrap();
        assert_eq!(consumed, n);
        assert!(matches!(msg, Incoming::Reply { .. }));
        assert_eq!(msg.body(), &[0x01]);
    }

    #[test]
    fn callback_reply_roundtrips_to_a_reply_with_matching_ids() {
        // 受け取ったコールバックに対し encode_callback_result で応答し、
        // それを read_message で読み返すと Reply（同 service/request/sequence）になる。
        let cb = MsgHeader {
            msg_type: MsgType::Invocation,
            service: service::BLE_CALLBACK,
            request: func::CB_GATTC_CALLBACK,
            sequence: 42,
        };
        let mut reply_buf = [0u8; 64];
        let n = encode_callback_result(&cb, APP_RESULT_SUCCESS, &mut reply_buf).unwrap();

        let (msg, consumed) = read_message(&reply_buf[..n]).unwrap();
        assert_eq!(consumed, n);
        match msg {
            Incoming::Reply { header, body } => {
                assert_eq!(header.msg_type, MsgType::Reply);
                assert_eq!(header.service, service::BLE_CALLBACK);
                assert_eq!(header.request, func::CB_GATTC_CALLBACK);
                assert_eq!(header.sequence, 42);
                assert_eq!(body, &APP_RESULT_SUCCESS.to_le_bytes());
            }
            other => panic!("expected Reply, got {other:?}"),
        }
    }

    #[test]
    fn encode_reply_supports_void_return() {
        let cb = MsgHeader {
            msg_type: MsgType::Invocation,
            service: service::BLE_CALLBACK,
            request: func::CB_HANDLE_GAP_MSG,
            sequence: 3,
        };
        let mut out = [0u8; 32];
        let n = encode_reply(&cb, &[], &mut out).unwrap();
        // フレームは「フレームヘッダ + コーデックヘッダ」のみ（本体なし）。
        assert_eq!(n, transport::HEADER_LEN + CODEC_HEADER);

        let (msg, _) = read_message(&out[..n]).unwrap();
        assert!(matches!(msg, Incoming::Reply { .. }));
        assert!(msg.body().is_empty());
    }

    /// `ble` のエンコーダで作ったフレームを受信側で読み返せること（送受の整合）。
    #[test]
    fn ble_encoded_frame_is_readable_by_read_message() {
        let mut out = [0u8; 64];
        // attr_write は Invocation（service 11）。受信側からは Other に分類される
        // （host が出すもので、firmware からは来ない）。ここではフレームの読み返しを確認。
        let n =
            ble::encode_attr_write(7, 0, 1, ble::WriteType::Command, 0x0010, &[0, 0x90], &mut out)
                .unwrap();
        let (msg, consumed) = read_message(&out[..n]).unwrap();
        assert_eq!(consumed, n);
        assert_eq!(msg.header().service, service::GATT_CLIENT);
        assert_eq!(msg.header().request, func::ATTR_WRITE);
    }
}
