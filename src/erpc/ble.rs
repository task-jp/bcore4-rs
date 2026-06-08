//! BLE central フローの eRPC 呼び出しエンコーダ。
//!
//! service / function ID は Seeed_Arduino_rpcUnified / seeed-ambd-firmware の
//! eRPC IDL に由来する。各エンコーダはコーデック本体を組み立て、
//! [`transport`] でフレーム化して `out` に全フレームを書き、総バイト数を返す。
//!
//! 非同期イベント（scan 結果・接続状態・GATT 通知/discovery 結果）は
//! firmware → host のコールバック（service [`service::BLE_CALLBACK`] = 13）で
//! 届く。その本体は Realtek SDK の生 struct であり、バイト配置は外部 SDK
//! ヘッダ依存のため本モジュールでは解釈しない（実機/SDK での確定が必要）。

use super::codec::{CodecError, MsgHeader, MsgType, Writer};
use super::transport::{self, FrameError};

/// eRPC service ID。
pub mod service {
    pub const BLE_HOST: u8 = 2;
    pub const GAP: u8 = 3;
    pub const GAP_LE: u8 = 5;
    pub const GAP_CONFIG: u8 = 6;
    pub const GAP_SCAN: u8 = 8;
    pub const GAP_CONN: u8 = 9;
    pub const GATT_CLIENT: u8 = 11;
    /// firmware → host コールバックのサービス。
    pub const BLE_CALLBACK: u8 = 13;
}

/// service ごとの function ID。
pub mod func {
    pub const BLE_INIT: u8 = 1; // service BLE_HOST
    pub const BLE_START: u8 = 2; // service BLE_HOST

    pub const LE_GAP_INIT: u8 = 1; // service GAP_LE
    pub const LE_GAP_MSG_INFO_WAY: u8 = 2; // service GAP_LE
    pub const LE_SET_GAP_PARAM: u8 = 4; // service GAP_LE

    pub const LE_SCAN_SET_PARAM: u8 = 1; // service GAP_SCAN
    pub const LE_SCAN_START: u8 = 3; // service GAP_SCAN
    pub const LE_SCAN_TIMER_START: u8 = 4; // service GAP_SCAN
    pub const LE_SCAN_STOP: u8 = 5; // service GAP_SCAN

    pub const LE_GET_CONN_ID: u8 = 4; // service GAP_CONN
    pub const LE_DISCONNECT: u8 = 7; // service GAP_CONN
    pub const LE_SET_CONN_PARAM: u8 = 11; // service GAP_CONN
    pub const LE_CONNECT: u8 = 12; // service GAP_CONN

    pub const CLIENT_INIT_NUM: u8 = 1; // service GATT_CLIENT (rpc_ble_client_init)
    pub const ADD_CLIENT: u8 = 2; // service GATT_CLIENT
    pub const CLIENT_INIT: u8 = 3; // service GATT_CLIENT
    pub const ALL_PRIMARY_SRV_DISCOVERY: u8 = 4; // service GATT_CLIENT
    pub const ALL_CHAR_DISCOVERY: u8 = 8; // service GATT_CLIENT
    pub const ATTR_READ: u8 = 12; // service GATT_CLIENT
    pub const ATTR_WRITE: u8 = 14; // service GATT_CLIENT

    // firmware → host コールバック（service BLE_CALLBACK）
    pub const CB_HANDLE_GAP_MSG: u8 = 1;
    pub const CB_GAP_CALLBACK: u8 = 2;
    pub const CB_GATTC_CALLBACK: u8 = 3;
    pub const CB_GATTS_CALLBACK: u8 = 4;
}

/// GATT 書き込み種別（`RPC_T_GATT_WRITE_TYPE`）。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum WriteType {
    /// Write Request（応答あり）。
    Request = 0x01,
    /// Write Command（応答なし＝write without response）。bCore はこれを使う。
    Command = 0x02,
    /// Signed Write Command。
    Signed = 0x04,
}

/// eRPC エンコードのエラー。
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum ErpcError {
    #[error(transparent)]
    Codec(#[from] CodecError),
    #[error(transparent)]
    Frame(#[from] FrameError),
}

/// シーケンス番号カウンタ。
#[derive(Debug, Default)]
pub struct Sequence(u32);

impl Sequence {
    pub fn new() -> Self {
        Self(0)
    }
    /// 次のシーケンス番号を返す（ラップアラウンドする）。
    pub fn next_seq(&mut self) -> u32 {
        let v = self.0;
        self.0 = self.0.wrapping_add(1);
        v
    }
}

/// 呼び出し本体に書き込む引数のスクラッチ最大長。bCore の用途には十分。
const SCRATCH: usize = 256;

/// コーデック本体を組み立ててフレーム化する共通処理。
fn build(
    service: u8,
    function: u8,
    sequence: u32,
    msg_type: MsgType,
    out: &mut [u8],
    write_args: impl FnOnce(&mut Writer) -> Result<(), CodecError>,
) -> Result<usize, ErpcError> {
    let header = MsgHeader {
        msg_type,
        service,
        request: function,
        sequence,
    };
    let mut scratch = [0u8; SCRATCH];
    let body_len = {
        let mut w = Writer::new(&mut scratch, &header)?;
        write_args(&mut w)?;
        w.position()
    };
    Ok(transport::write_frame(&scratch[..body_len], out)?)
}

/// `rpc_ble_init() -> bool`
pub fn encode_ble_init(seq: u32, out: &mut [u8]) -> Result<usize, ErpcError> {
    build(
        service::BLE_HOST,
        func::BLE_INIT,
        seq,
        MsgType::Invocation,
        out,
        |_w| Ok(()),
    )
}

/// `rpc_ble_start() -> void`
pub fn encode_ble_start(seq: u32, out: &mut [u8]) -> Result<usize, ErpcError> {
    build(
        service::BLE_HOST,
        func::BLE_START,
        seq,
        MsgType::Invocation,
        out,
        |_w| Ok(()),
    )
}

/// `rpc_le_gap_init(uint8 link_num) -> bool`
pub fn encode_le_gap_init(seq: u32, link_num: u8, out: &mut [u8]) -> Result<usize, ErpcError> {
    build(
        service::GAP_LE,
        func::LE_GAP_INIT,
        seq,
        MsgType::Invocation,
        out,
        |w| w.write_u8(link_num),
    )
}

/// `rpc_le_scan_start() -> RPC_T_GAP_CAUSE`
pub fn encode_le_scan_start(seq: u32, out: &mut [u8]) -> Result<usize, ErpcError> {
    build(
        service::GAP_SCAN,
        func::LE_SCAN_START,
        seq,
        MsgType::Invocation,
        out,
        |_w| Ok(()),
    )
}

/// `rpc_le_scan_timer_start(uint32 tick) -> RPC_T_GAP_CAUSE`（tick はマイクロ秒）
pub fn encode_le_scan_timer_start(
    seq: u32,
    tick_us: u32,
    out: &mut [u8],
) -> Result<usize, ErpcError> {
    build(
        service::GAP_SCAN,
        func::LE_SCAN_TIMER_START,
        seq,
        MsgType::Invocation,
        out,
        |w| w.write_u32(tick_us),
    )
}

/// `rpc_le_scan_stop() -> RPC_T_GAP_CAUSE`
pub fn encode_le_scan_stop(seq: u32, out: &mut [u8]) -> Result<usize, ErpcError> {
    build(
        service::GAP_SCAN,
        func::LE_SCAN_STOP,
        seq,
        MsgType::Invocation,
        out,
        |_w| Ok(()),
    )
}

/// `rpc_le_connect(uint8 init_phys, uint8[6] remote_bd, i32 remote_bd_type,
/// i32 local_bd_type, uint16 scan_timeout) -> RPC_T_GAP_CAUSE`
#[allow(clippy::too_many_arguments)]
pub fn encode_le_connect(
    seq: u32,
    init_phys: u8,
    remote_bd: &[u8; 6],
    remote_bd_type: i32,
    local_bd_type: i32,
    scan_timeout: u16,
    out: &mut [u8],
) -> Result<usize, ErpcError> {
    build(
        service::GAP_CONN,
        func::LE_CONNECT,
        seq,
        MsgType::Invocation,
        out,
        |w| {
            w.write_u8(init_phys)?;
            w.write_fixed(remote_bd)?;
            w.write_i32(remote_bd_type)?;
            w.write_i32(local_bd_type)?;
            w.write_u16(scan_timeout)
        },
    )
}

/// `rpc_le_get_conn_id(uint8[6] bd_addr, uint8 bd_type, out uint8 conn_id) -> bool`
///
/// 接続したアドレスから conn_id を取得する（接続後 discovery に必須。conn_id を
/// 0 と決め打ちすると discovery が空振りする）。応答本体に out パラメータ conn_id と
/// 戻り値 bool が並ぶ。
pub fn encode_le_get_conn_id(
    seq: u32,
    bd_addr: &[u8; 6],
    bd_type: u8,
    out: &mut [u8],
) -> Result<usize, ErpcError> {
    build(
        service::GAP_CONN,
        func::LE_GET_CONN_ID,
        seq,
        MsgType::Invocation,
        out,
        |w| {
            w.write_fixed(bd_addr)?;
            w.write_u8(bd_type)
        },
    )
}

/// `rpc_le_disconnect(uint8 conn_id) -> RPC_T_GAP_CAUSE`
pub fn encode_le_disconnect(seq: u32, conn_id: u8, out: &mut [u8]) -> Result<usize, ErpcError> {
    build(
        service::GAP_CONN,
        func::LE_DISCONNECT,
        seq,
        MsgType::Invocation,
        out,
        |w| w.write_u8(conn_id),
    )
}

/// `rpc_ble_client_init(uint8 num) -> bool`
pub fn encode_ble_client_init(seq: u32, num: u8, out: &mut [u8]) -> Result<usize, ErpcError> {
    build(
        service::GATT_CLIENT,
        func::CLIENT_INIT_NUM,
        seq,
        MsgType::Invocation,
        out,
        |w| w.write_u8(num),
    )
}

/// `rpc_ble_add_client(uint8 app_id, uint8 link_num) -> uint8`
pub fn encode_ble_add_client(
    seq: u32,
    app_id: u8,
    link_num: u8,
    out: &mut [u8],
) -> Result<usize, ErpcError> {
    build(
        service::GATT_CLIENT,
        func::ADD_CLIENT,
        seq,
        MsgType::Invocation,
        out,
        |w| {
            w.write_u8(app_id)?;
            w.write_u8(link_num)
        },
    )
}

/// `rpc_client_all_primary_srv_discovery(uint8 conn_id, uint8 client_id) -> RPC_T_GAP_CAUSE`
pub fn encode_all_primary_srv_discovery(
    seq: u32,
    conn_id: u8,
    client_id: u8,
    out: &mut [u8],
) -> Result<usize, ErpcError> {
    build(
        service::GATT_CLIENT,
        func::ALL_PRIMARY_SRV_DISCOVERY,
        seq,
        MsgType::Invocation,
        out,
        |w| {
            w.write_u8(conn_id)?;
            w.write_u8(client_id)
        },
    )
}

/// `rpc_client_all_char_discovery(uint8 conn_id, uint8 client_id, uint16 start, uint16 end)
/// -> RPC_T_GAP_CAUSE`
pub fn encode_all_char_discovery(
    seq: u32,
    conn_id: u8,
    client_id: u8,
    start_handle: u16,
    end_handle: u16,
    out: &mut [u8],
) -> Result<usize, ErpcError> {
    build(
        service::GATT_CLIENT,
        func::ALL_CHAR_DISCOVERY,
        seq,
        MsgType::Invocation,
        out,
        |w| {
            w.write_u8(conn_id)?;
            w.write_u8(client_id)?;
            w.write_u16(start_handle)?;
            w.write_u16(end_handle)
        },
    )
}

/// `rpc_client_attr_write(uint8 conn_id, uint8 client_id, i32 write_type, uint16 handle,
/// binary data) -> RPC_T_GAP_CAUSE`
///
/// bCore へのモーター/サーボ/ポート/Burst 送信はこの呼び出しで行う
/// （`data` に [`crate::protocol`] が生成したペイロード、`write_type` は
/// [`WriteType::Command`]）。
pub fn encode_attr_write(
    seq: u32,
    conn_id: u8,
    client_id: u8,
    write_type: WriteType,
    handle: u16,
    data: &[u8],
    out: &mut [u8],
) -> Result<usize, ErpcError> {
    build(
        service::GATT_CLIENT,
        func::ATTR_WRITE,
        seq,
        MsgType::Invocation,
        out,
        |w| {
            w.write_u8(conn_id)?;
            w.write_u8(client_id)?;
            w.write_i32(write_type as i32)?;
            w.write_u16(handle)?;
            w.write_binary(data)
        },
    )
}

/// `rpc_client_attr_read(uint8 conn_id, uint8 client_id, uint16 handle) -> RPC_T_GAP_CAUSE`
///
/// 読み出し結果は gattc コールバック（service BLE_CALLBACK / `CB_GATTC_CALLBACK`）で返る。
pub fn encode_attr_read(
    seq: u32,
    conn_id: u8,
    client_id: u8,
    handle: u16,
    out: &mut [u8],
) -> Result<usize, ErpcError> {
    build(
        service::GATT_CLIENT,
        func::ATTR_READ,
        seq,
        MsgType::Invocation,
        out,
        |w| {
            w.write_u8(conn_id)?;
            w.write_u8(client_id)?;
            w.write_u16(handle)
        },
    )
}

/// 広告データ(adv_data)から Complete/Shortened Local Name(AD type 0x09/0x08)の
/// 値スライスを返す。スキャン結果からデバイス名を取り出すのに使う。
pub fn find_ad_local_name(adv: &[u8]) -> Option<&[u8]> {
    let mut i = 0;
    while i + 1 < adv.len() {
        let l = adv[i] as usize;
        if l == 0 {
            break;
        }
        let t = adv[i + 1];
        let vstart = i + 2;
        let vend = (i + 1 + l).min(adv.len());
        // 0x08=Shortened / 0x09=Complete Local Name。
        if (t == 0x08 || t == 0x09) && vstart < vend {
            return Some(&adv[vstart..vend]);
        }
        i += 1 + l;
    }
    None
}

/// gattc 読み結果コールバック本体から、指定ハンドルの 2byte 値(LE u16)を取り出す。
/// 本体内で handle(LE) を探し、その後ろに続く値長 2 の eRPC binary
/// (`02 00 00 00 <lo> <hi>`)を読む（バッテリ mV 等の読み出し用）。
/// handle を起点にするので、本体に別の 2byte binary が紛れても誤読しない。
pub fn parse_read_u16(body: &[u8], handle: u16) -> Option<u16> {
    let h = handle.to_le_bytes();
    let mut i = 0;
    while i + 2 <= body.len() {
        if body[i] == h[0] && body[i + 1] == h[1] {
            let mut j = i + 2;
            while j + 6 <= body.len() {
                if body[j] == 0x02 && body[j + 1] == 0 && body[j + 2] == 0 && body[j + 3] == 0 {
                    return Some(u16::from_le_bytes([body[j + 4], body[j + 5]]));
                }
                j += 1;
            }
        }
        i += 1;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::super::codec::{Reader, HEADER_LEN as CODEC_HEADER};
    use super::super::transport::HEADER_LEN as FRAME_HEADER;
    use super::*;

    /// フレーム全体からコーデック本体（フレームヘッダを除いた部分）を取り出す。
    fn body(frame: &[u8], len: usize) -> &[u8] {
        &frame[FRAME_HEADER..len]
    }

    #[test]
    fn attr_write_layout_is_exact() {
        let mut out = [0u8; 64];
        // bCore: Set Motor PWM 相当のペイロード [ch=0, value=0x90] を handle 0x0010 へ。
        let data = [0x00u8, 0x90];
        let n = encode_attr_write(7, 0, 1, WriteType::Command, 0x0010, &data, &mut out).unwrap();
        let b = body(&out, n);

        // コーデックヘッダ
        let (header, mut r) = Reader::new(b).unwrap();
        assert_eq!(header.service, service::GATT_CLIENT);
        assert_eq!(header.request, func::ATTR_WRITE);
        assert_eq!(header.msg_type, MsgType::Invocation);
        assert_eq!(header.sequence, 7);

        // 引数: conn_id, client_id, write_type(i32), handle(u16), binary(len+data)
        assert_eq!(r.read_u8().unwrap(), 0); // conn_id
        assert_eq!(r.read_u8().unwrap(), 1); // client_id
        assert_eq!(r.read_i32().unwrap(), 0x02); // WriteType::Command
        assert_eq!(r.read_u16().unwrap(), 0x0010); // handle
        assert_eq!(r.read_binary().unwrap(), &data); // payload

        // 生バイトでも write_type=0x02 が i32 LE で並ぶことを確認
        // body: [codec header 8][conn 1][client 1][wtype 4][handle 2][len 4][data 2]
        let wtype = &b[CODEC_HEADER + 2..CODEC_HEADER + 6];
        assert_eq!(wtype, &[0x02, 0x00, 0x00, 0x00]);
    }

    #[test]
    fn le_connect_layout_is_exact() {
        let mut out = [0u8; 64];
        let addr = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
        let n = encode_le_connect(3, 0, &addr, 0, 0, 1000, &mut out).unwrap();
        let b = body(&out, n);

        let (header, mut r) = Reader::new(b).unwrap();
        assert_eq!(header.service, service::GAP_CONN);
        assert_eq!(header.request, func::LE_CONNECT);

        assert_eq!(r.read_u8().unwrap(), 0); // init_phys
        assert_eq!(r.read_fixed(6).unwrap(), &addr); // remote_bd (長さ前置なし)
        assert_eq!(r.read_i32().unwrap(), 0); // remote_bd_type
        assert_eq!(r.read_i32().unwrap(), 0); // local_bd_type
        assert_eq!(r.read_u16().unwrap(), 1000); // scan_timeout
    }

    #[test]
    fn frame_crc_is_consistent() {
        let mut out = [0u8; 64];
        let n = encode_ble_init(0, &mut out).unwrap();
        // フレームヘッダの size/crc が本体と整合すること。
        let (size, crc) = transport::parse_header(&out[..FRAME_HEADER]).unwrap();
        let b = body(&out, n);
        assert_eq!(size as usize, b.len());
        transport::check_body(b, crc).unwrap();
    }

    #[test]
    fn sequence_increments_and_wraps() {
        let mut s = Sequence::new();
        assert_eq!(s.next_seq(), 0);
        assert_eq!(s.next_seq(), 1);
        let mut s2 = Sequence(u32::MAX);
        assert_eq!(s2.next_seq(), u32::MAX);
        assert_eq!(s2.next_seq(), 0);
    }

    #[test]
    fn attr_read_layout_is_exact() {
        let mut out = [0u8; 64];
        let n = encode_attr_read(5, 0, 1, 0x001b, &mut out).unwrap();
        let b = body(&out, n);

        let (header, mut r) = Reader::new(b).unwrap();
        assert_eq!(header.service, service::GATT_CLIENT);
        assert_eq!(header.request, func::ATTR_READ);
        assert_eq!(header.sequence, 5);

        assert_eq!(r.read_u8().unwrap(), 0); // conn_id
        assert_eq!(r.read_u8().unwrap(), 1); // client_id
        assert_eq!(r.read_u16().unwrap(), 0x001b); // handle
    }

    #[test]
    fn get_conn_id_layout_is_exact() {
        let mut out = [0u8; 64];
        let addr = [0x90, 0x35, 0xea, 0x07, 0x8b, 0xf3];
        let n = encode_le_get_conn_id(2, &addr, 0, &mut out).unwrap();
        let b = body(&out, n);

        let (header, mut r) = Reader::new(b).unwrap();
        assert_eq!(header.service, service::GAP_CONN);
        assert_eq!(header.request, func::LE_GET_CONN_ID);

        assert_eq!(r.read_fixed(6).unwrap(), &addr); // bd_addr (長さ前置なし)
        assert_eq!(r.read_u8().unwrap(), 0); // bd_type
    }

    #[test]
    fn ad_local_name_extracted() {
        // flags(02 01 06) + complete local name(0x09) "bCore_"
        let adv = [
            0x02, 0x01, 0x06, // flags
            0x07, 0x09, b'b', b'C', b'o', b'r', b'e', b'_', // 0x09=complete name
        ];
        assert_eq!(find_ad_local_name(&adv), Some(&b"bCore_"[..]));
        // 名前 AD が無ければ None。
        assert_eq!(find_ad_local_name(&[0x02, 0x01, 0x06]), None);
        // 長さが本体を超えても範囲外アクセスしない。
        assert!(find_ad_local_name(&[0x09, 0x09, b'a']).is_some());
    }

    #[test]
    fn read_u16_anchored_on_handle() {
        // ノイズ + handle 0x001b(1b 00) + 値長2 binary(02 00 00 00 7a 12 = 0x127a=4730mV)
        let body = [
            0xaa, 0xbb, // 前置ノイズ
            0x1b, 0x00, // handle 0x001b (LE)
            0x99, // 中間バイト
            0x02, 0x00, 0x00, 0x00, 0x7a, 0x12, // binary len=2, value=0x127a
        ];
        assert_eq!(parse_read_u16(&body, 0x001b), Some(0x127a));
        // 一致するハンドルが無ければ None。
        assert_eq!(parse_read_u16(&body, 0x0024), None);
        // 短すぎる本体でも安全に None。
        assert_eq!(parse_read_u16(&[0x1b, 0x00], 0x001b), None);
    }
}
