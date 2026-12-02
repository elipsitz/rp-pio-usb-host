use crate::crc::{calc_crc5, calc_crc16};

/// Maximum DATA payload handled by this host for control, bulk, and interrupt endpoints.
///
/// Low-/full-speed endpoint maximum packet sizes for the transfer types this
/// crate implements are at most 64 bytes (USB 2.0 chapters 5.5, 5.7, and 5.8).
pub(crate) const MAX_DATA_PAYLOAD_BYTES: usize = 64;
/// Maximum raw packet buffer: SYNC, PID, DATA payload, and CRC16.
pub(crate) const MAX_DATA_PACKET_BYTES: usize = MAX_DATA_PAYLOAD_BYTES + 4;
/// Worst-case FIFO words for a 64-byte DATA packet.
///
/// Bit stuffing inserts at most one bit after six consecutive one bits
/// (USB 2.0 §7.1.9). A 68-byte packet produces at most 636 symbols including
/// EOP, which fits in 40 32-bit words (16 symbols per word).
pub(crate) const MAX_DATA_PACKET_WORDS: usize = 40;

/// 2-bit TX symbols = `out pc` jump targets into the `usb_tx` player
/// (`usb_tx.pio`): SE0=0, idle-J=1, COMP=2, K=3.
/// Single-ended-zero symbol; the player drives both lines low.
const SYM_SE0: u8 = 0;
/// Logical idle-J symbol for the currently selected TX PIO program.
const SYM_J: u8 = 1;
/// Completion symbol; the player releases D+/D- to inputs after EOP.
const SYM_COMP: u8 = 2;
/// Logical K symbol for the currently selected TX PIO program.
const SYM_K: u8 = 3;

/// Encode a raw USB packet directly into big-endian TX FIFO words.
///
/// USB sends each byte LSB-first with NRZI coding (USB 2.0 §7.1.8) and inserts
/// a stuff bit after six consecutive one bits (§7.1.9). Each 32-bit word holds
/// 16 two-bit symbols, MSB-first, matching the TX PIO shift direction.
///
/// This function appends `SE0` and `COMP` for EOP (§7.1.7.2), pads the final
/// word with idle-J symbols, and returns the word count. It runs from RAM to
/// avoid flash cache latency during packet preparation.
#[unsafe(link_section = ".data.ram_func")]
#[inline(never)]
fn encode_direct(pkt: &[u8], words: &mut [u32]) -> Option<usize> {
    // Check worst-case output size once: 8 bits per byte, up to 1 stuff bit
    // per 6 ones, and 2 EOP symbols.
    let raw_bits = pkt.len() * 8;
    let max_symbols = raw_bits + raw_bits / 6 + 2;
    if max_symbols.div_ceil(16) > words.len() {
        return None;
    }

    let mut state_j = true;
    let mut stuffing: u32 = 6;
    let mut cur_word: u32 = 0;
    let mut syms_in_word: u32 = 0;
    let mut word_idx: usize = 0;

    macro_rules! emit {
        ($sym:expr) => {{
            cur_word = (cur_word << 2) | ($sym as u32);
            syms_in_word += 1;
            if syms_in_word == 16 {
                words[word_idx] = cur_word;
                word_idx += 1;
                cur_word = 0;
                syms_in_word = 0;
            }
        }};
    }

    for &byte in pkt {
        let mut b = byte;
        for _ in 0..8 {
            if (b & 1) != 0 {
                // '1' keeps the current line state.
                emit!(if state_j { SYM_J } else { SYM_K });
                stuffing -= 1;
            } else {
                // '0' toggles the line state.
                state_j = !state_j;
                emit!(if state_j { SYM_J } else { SYM_K });
                stuffing = 6;
            }
            if stuffing == 0 {
                // Insert a forced transition after six consecutive ones.
                state_j = !state_j;
                emit!(if state_j { SYM_J } else { SYM_K });
                stuffing = 6;
            }
            b >>= 1;
        }
    }

    // Append EOP (SE0 then COMP) and pad the tail word with idle-J symbols.
    emit!(SYM_SE0);
    emit!(SYM_COMP);
    if syms_in_word != 0 {
        while syms_in_word < 16 {
            cur_word = (cur_word << 2) | (SYM_J as u32);
            syms_in_word += 1;
        }
        words[word_idx] = cur_word;
        word_idx += 1;
    }

    Some(word_idx)
}

/// FIFO-ready encoding of `[SYNC, ACK]`.
pub(crate) const ACK_PACKET: [u32; 2] = [0xdddf5d7f, 0x25555555];

/// FIFO-ready low-speed keep-alive packet.
///
/// The empty packet encodes to the EOP sequence plus idle padding; at the
/// low-speed TX clock the SE0 interval is exactly two low-speed bit times, the
/// keep-alive form required by USB 2.0 §11.8.4.1.
pub(crate) const LS_KEEPALIVE_PACKET: [u32; 1] = [0x25555555];

/// Build a FIFO-ready SOF packet for an 11-bit frame number.
///
/// SOF token format and the 11-bit frame number are defined in USB 2.0 §8.4.3.
/// SOF packets encode to 9 or 10 symbol-bytes after bit-stuffing, so they always
/// fit in exactly three FIFO words.
pub(crate) fn build_sof(frame: u16) -> [u32; 3] {
    let f = frame & 0x7ff;
    let crc5 = calc_crc5(f);
    let pkt = [
        crate::pid::USB_SYNC,
        crate::pid::USB_PID_SOF,
        (f & 0xff) as u8,
        (((f >> 8) & 0x07) as u8) | (crc5 << 3),
    ];
    let mut words = [0x55555555u32; 3];
    let n = match encode_direct(&pkt, &mut words) {
        Some(n) => n,
        None => unreachable!("SOF packet fits fixed TX buffers"),
    };
    debug_assert_eq!(n, words.len());
    words
}

/// Build a FIFO-ready token packet.
///
/// `pid` is IN, OUT, or SETUP; `addr` is the 7-bit device address and `ep` the
/// 4-bit endpoint number. Token packet format is defined in USB 2.0 §8.4.1.
///
/// Token packets encode to 9 or 10 symbol-bytes after bit-stuffing, so they
/// always fit in exactly 3 FIFO words.
pub(crate) fn build_token(pid: u8, addr: u8, ep: u8) -> [u32; 3] {
    let dat: u16 = (((ep & 0x0f) as u16) << 7) | (addr & 0x7f) as u16;
    let crc5 = calc_crc5(dat);
    let pkt = [
        crate::pid::USB_SYNC,
        pid,
        (dat & 0xff) as u8,
        (crc5 << 3) | (((dat >> 8) & 0x1f) as u8),
    ];
    let mut words = [0x55555555u32; 3];
    let n = match encode_direct(&pkt, &mut words) {
        Some(n) => n,
        None => unreachable!("token packet fits fixed TX buffers"),
    };
    debug_assert_eq!(n, words.len());
    words
}

/// Build the raw `[SYNC, DATAx, payload, CRC16]` packet before line encoding.
fn build_data_packet(pid: u8, payload: &[u8], out: &mut [u8]) -> Option<usize> {
    if payload.len() > MAX_DATA_PAYLOAD_BYTES || out.len() < payload.len() + 4 {
        return None;
    }
    out[0] = crate::pid::USB_SYNC;
    out[1] = pid;
    let mut len = 2;
    for &b in payload {
        out[len] = b;
        len += 1;
    }
    let crc = calc_crc16(payload);
    out[len] = (crc & 0xff) as u8;
    out[len + 1] = (crc >> 8) as u8;
    Some(len + 2)
}

/// Build a FIFO-ready DATA0/DATA1 packet into `words`.
///
/// DATA packet format and CRC16 placement are defined in USB 2.0 §8.4.4 and
/// §8.3.5. `pid` must be `USB_PID_DATA0` or `USB_PID_DATA1`.
///
/// `packet` must hold at least `payload.len() + 4` bytes, and `words` must hold
/// the encoded FIFO words. Returns the initialized prefix of `words`.
pub(crate) fn build_data<'w>(
    pid: u8,
    payload: &[u8],
    packet: &mut [u8],
    words: &'w mut [u32],
) -> Option<&'w [u32]> {
    let n = build_data_packet(pid, payload, packet)?;
    let n = encode_direct(&packet[..n], words)?;
    Some(&words[..n])
}
