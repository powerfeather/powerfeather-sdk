//! 3GPP TS 27.010 basic mode for the Zephyr Wing profile (N1 = 127).
use crate::{modem::Modem, ppp::Ppp};
use std::collections::VecDeque;

const FLAG: u8 = 0xf9;
const SABM: u8 = 0x3f; // P/F set on link commands and acknowledgements
const DISC: u8 = 0x53;
const UA: u8 = 0x73;
const UIH: u8 = 0xef;
const MTU: usize = 127;

#[derive(Default)]
pub(crate) struct Cmux {
    rx: Vec<u8>,
    open: [bool; 4],
    lines: [Vec<u8>; 2],
    apn: bool,
    ppp: Option<Ppp>,
    closed: bool,
}

impl Cmux {
    pub(crate) fn closed(&self) -> bool {
        self.closed
    }

    pub(crate) fn receive(&mut self, data: &[u8], modem: &mut Modem) {
        for (index, &byte) in data.iter().enumerate() {
            if self.closed {
                modem.at(&data[index..]);
                return;
            }
            if (self.rx.is_empty() && byte != FLAG) || (self.rx.len() == 1 && byte == FLAG) {
                continue;
            }
            self.rx.push(byte);
            if self.rx.len() < 4 {
                continue;
            }
            // Single-octet address and length. The host is the initiator.
            let address = self.rx[1];
            let control = self.rx[2];
            let length = self.rx[3];
            if address & 3 != 3 || address >> 2 > 3 || length & 1 == 0 {
                self.rx.clear();
                continue;
            }
            // FLAG is legal in a basic-mode information field, including PPP.
            if self.rx.len() < 6 + usize::from(length >> 1) {
                continue;
            }
            let mut frame = std::mem::take(&mut self.rx);
            let end = frame.len() - 2;
            if byte == FLAG && frame[end] == fcs(&frame[1..4]) {
                self.dispatch(address, control, &frame[4..end], modem);
            }
            frame.clear();
            if byte == FLAG {
                frame.push(FLAG);
            }
            self.rx = frame;
        }
    }

    fn dispatch(&mut self, address: u8, control: u8, data: &[u8], modem: &mut Modem) {
        let channel = usize::from(address >> 2);
        if channel != 0 && !self.open[0] {
            return;
        }
        match control {
            SABM if data.is_empty() => {
                self.open[channel] = true;
                frame(&mut modem.tx, address, UA, &[]);
            }
            DISC if data.is_empty() && self.open[channel] => {
                self.open[channel] = false;
                self.closed = channel == 0;
                if channel == 2 {
                    self.ppp = None;
                }
                if matches!(channel, 1 | 2) {
                    self.lines[channel - 1].clear();
                }
                frame(&mut modem.tx, address, UA, &[]);
            }
            UIH if self.open[channel] => match channel {
                0 => match *data {
                    [0xc3, 1] => {
                        // Close down the multiplexer before resuming plain AT.
                        frame(&mut modem.tx, address, UIH, &[0xc1, 1]);
                        self.closed = true;
                    }
                    // Acknowledge Zephyr's Modem Status Command on DLCI open.
                    [0xe3, 5, dlci @ (7 | 11 | 15), 0x8d] if self.open[usize::from(dlci >> 2)] => {
                        frame(&mut modem.tx, address, UIH, &[0xe1, 5, dlci, 0x8d]);
                    }
                    _ => {}
                },
                1 | 2 => self.cellular(channel, data, modem),
                3 => {
                    // Frame only this channel's new replies, preserving any
                    // earlier UART output still waiting for transmission.
                    let mut replies = std::mem::take(&mut modem.tx);
                    modem.at(data);
                    std::mem::swap(&mut replies, &mut modem.tx);
                    send(&mut modem.tx, 3, replies.make_contiguous());
                }
                _ => unreachable!(),
            },
            _ => {}
        }
    }

    fn cellular(&mut self, channel: usize, data: &[u8], modem: &mut Modem) {
        let line = &mut self.lines[channel - 1];
        for (index, &byte) in data.iter().enumerate() {
            if channel == 2 {
                if let Some(ppp) = self.ppp.as_mut() {
                    send(&mut modem.tx, 2, &ppp.receive(&data[index..]));
                    if ppp.terminated {
                        self.ppp = None;
                    }
                    return;
                }
            }
            if byte != b'\r' {
                if line.len() < 64 {
                    line.push(byte);
                }
                continue;
            }
            let reply: &[u8] = match (channel, line.as_slice()) {
                (1, command) if command == modem.profile.context.as_bytes() => {
                    self.apn = true;
                    b"OK\r\n"
                }
                (1, b"AT+CEREG?") if modem.deny => b"+CEREG: 1,3\r\nOK\r\n",
                (1, b"AT+CEREG?") if modem.searching => b"+CEREG: 1,2\r\nOK\r\n",
                (1, b"AT+CEREG?") => b"+CEREG: 1,1\r\nOK\r\n",
                (2, b"ATD*99***1#") if self.apn => {
                    if modem.no_dial || modem.no_sim || modem.deny {
                        b"NO CARRIER\r\n"
                    } else {
                        self.ppp = Some(Ppp::new(modem.profile));
                        modem.delay_reply = modem.late_connect;
                        b"CONNECT\r\n"
                    }
                }
                _ => b"ERROR\r\n",
            };
            line.clear();
            send(&mut modem.tx, channel as u8, reply);
        }
    }
}

fn send(tx: &mut VecDeque<u8>, channel: u8, data: &[u8]) {
    for chunk in data.chunks(MTU) {
        frame(tx, channel << 2 | 1, UIH, chunk);
    }
}

fn frame(tx: &mut VecDeque<u8>, address: u8, control: u8, data: &[u8]) {
    let header = [address, control, (data.len() as u8) << 1 | 1];
    tx.push_back(FLAG);
    tx.extend(header);
    tx.extend(data);
    tx.extend([fcs(&header), FLAG]);
}

// UIH protects just the header. SABM, DISC and UA have no payload.
fn fcs(header: &[u8]) -> u8 {
    let mut crc = 0xff;
    for &byte in header {
        crc ^= byte;
        for _ in 0..8 {
            crc = (crc >> 1) ^ if crc & 1 != 0 { 0xe0 } else { 0 };
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fragmented_link_commands_and_close_down() {
        let mut modem = Modem::default();
        modem.receive(b"ATE0\rAT+CMUX=0,0,5,127\r");
        modem.tx.clear();
        // Independent wire examples from Zephyr's tests/subsys/modem/modem_cmux.
        let commands = [
            FLAG, 7, SABM, 1, 0xde, FLAG, // before control channel
            FLAG, 3, SABM, 1, 0x1d, FLAG, // corrupt FCS
            FLAG, 3, SABM, 1, 0x1c, FLAG, FLAG, 7, SABM, 1, 0xde, FLAG, FLAG, 3, UIH, 9, 0xe3, 5,
            7, 0x8d, 0xfb, FLAG, FLAG, 7, DISC, 1, 0x3f, FLAG,
        ];
        for byte in commands {
            modem.receive(&[byte]);
        }
        modem.receive(&[FLAG, 3, UIH, 5, 0xc3, 1, 0xf2, FLAG, b'A', b'T', b'\r']);
        let mut expected = vec![
            FLAG, 3, UA, 1, 0xd7, FLAG, FLAG, 7, UA, 1, 0x15, FLAG, FLAG, 3, UIH, 9, 0xe1, 5, 7,
            0x8d, 0xfb, FLAG, FLAG, 7, UA, 1, 0x15, FLAG, FLAG, 3, UIH, 5, 0xc1, 1, 0xf2, FLAG,
        ];
        expected.extend(b"\r\nOK\r\n");
        assert_eq!(modem.tx.make_contiguous(), expected);
    }

    #[test]
    fn auxiliary_dial_requires_its_own_context() {
        let mut cmux = Cmux::default();
        let mut modem = Modem::default();
        modem.profile = crate::AUXILIARY;
        cmux.cellular(1, b"AT+CGDCONT=1,\"IP\",\"test.apn\"\r", &mut modem);
        cmux.cellular(2, b"ATD*99***1#\r", &mut modem);
        assert!(cmux.ppp.is_none());
        cmux.cellular(1, b"AT+CGDCONT=1,\"IP\",\"aux.apn\"\r", &mut modem);
        cmux.cellular(2, b"ATD*99***1#\r", &mut modem);
        assert!(cmux.ppp.is_some());
    }

    #[test]
    fn interleaves_commands_and_requires_apn_before_dial() {
        let mut cmux = Cmux::default();
        let mut modem = Modem::default();
        modem.at(b"ATE0\r");
        let mut data = VecDeque::new();
        for address in [3, 7, 11, 15] {
            frame(&mut data, address, SABM, &[]);
        }
        cmux.receive(data.make_contiguous(), &mut modem);
        modem.tx.clear();
        data.clear();
        frame(&mut data, 7, UIH, b"AT+CGDCONT=1,");
        frame(&mut data, 11, UIH, b"ATD*99***1#\r");
        frame(&mut data, 15, UIH, b"AT+CG");
        frame(&mut data, 7, UIH, b"\"IP\",\"test.apn\"\r");
        frame(&mut data, 11, UIH, b"ATD*99***1#\r");
        frame(&mut data, 15, UIH, b"MM\r");
        for chunk in data.make_contiguous().chunks(3) {
            cmux.receive(chunk, &mut modem);
        }
        let mut expected = VecDeque::new();
        send(&mut expected, 2, b"ERROR\r\n");
        send(&mut expected, 1, b"OK\r\n");
        send(&mut expected, 2, b"CONNECT\r\n");
        send(&mut expected, 3, b"\r\nSIMCOM_SIM7080\r\n\r\nOK\r\n");
        assert_eq!(modem.tx, expected);
        assert!(cmux.ppp.is_some());
    }
}
