//! Deterministic examples from the SIM7070/7080/7090 AT manual V1.05.
//! Only the fixture's carrier, SIM, SMS and GNSS data exist.
use crate::{cmux::Cmux, ppp::Ppp, Profile};
use std::collections::VecDeque;

const OK: &str = "\r\nOK\r\n";
const ERROR: &str = "\r\nERROR\r\n";
const DELIVER: &str = "0004039121F30008622110000000000465E5672C";
const BINARY: &str = "0004039121F30004622110000000000400010203";

#[derive(Default)]
pub struct Modem {
    pub(crate) profile: Profile,
    pub tx: VecDeque<u8>,
    pub shutdown: bool,
    pub sleeping: bool,
    pub ring: bool,
    pub no_sim: bool,
    pub hang_shutdown: bool,
    pub deny: bool,
    pub no_dial: bool,
    pub booting: bool,
    pub searching: bool,
    pub late_connect: bool,
    pub delay_reply: bool,
    echo_off: bool,
    registered: bool,
    apn: bool,
    gnss: bool,
    fix: bool,
    psm: bool,
    edrx: bool,
    pdu: bool,
    submit: bool,
    deleted: bool,
    notify: bool,
    ri: bool,
    line: Vec<u8>,
    ppp: Option<Ppp>,
    cmux: Option<Cmux>,
}

impl Modem {
    pub fn receive(&mut self, bytes: &[u8]) {
        if let Some(mut cmux) = self.cmux.take() {
            cmux.receive(bytes, self);
            if !cmux.closed() {
                self.cmux = Some(cmux);
            }
            return;
        }
        if let Some(ppp) = self.ppp.as_mut() {
            self.tx.extend(ppp.receive(bytes));
            if ppp.terminated {
                self.ppp = None;
                self.tx.extend(b"\r\nNO CARRIER\r\n");
            }
            return;
        }
        self.at(bytes);
    }

    pub(crate) fn at(&mut self, bytes: &[u8]) {
        for &c in bytes {
            if self.submit && c == 0x1b {
                self.submit = false;
                self.line.clear();
                self.tx.extend(OK.as_bytes());
            } else if (self.submit && c == 0x1a) || (!self.submit && c == b'\r') {
                let input = std::mem::take(&mut self.line);
                let line = std::str::from_utf8(&input).unwrap_or("");
                if !self.echo_off {
                    self.tx.extend(&input);
                    self.tx.push_back(b'\r');
                }
                let reply = self.answer(line);
                self.tx.extend(reply.as_bytes());
            } else if c != b'\n' && self.line.len() < 400 {
                self.line.push(c);
            }
        }
    }

    fn answer(&mut self, line: &str) -> &'static str {
        if std::mem::take(&mut self.submit) {
            return match line {
                "0001000281240000029B32" => "\r\n+CMGS: 7\r\n\r\nOK\r\n", // € to 42
                _ => "\r\n+CMS ERROR: 304\r\n",
            };
        }

        match line {
            "AT" => OK,
            "ATE0" => {
                self.echo_off = true;
                OK
            }
            "AT+CGMM" => {
                // Late boot indications can interleave with identification.
                if std::mem::take(&mut self.booting) {
                    self.tx.extend(b"\r\n+CFUN: 1\r\n");
                    if !self.no_sim {
                        self.tx.extend(b"+CPIN: READY\r\nSMS Ready\r\n");
                    }
                }
                "\r\nSIMCOM_SIM7080\r\n\r\nOK\r\n"
            }
            "AT+CGSN" => self.profile.imei,
            "AT+CMUX=0,0,5,127" => {
                self.cmux = Some(Cmux::default());
                OK
            }
            "AT+CGMR" => self.profile.firmware,
            "AT+CPIN?" if self.no_sim => "\r\n+CME ERROR: 10\r\n",
            "AT+CPIN?" => "\r\n+CPIN: READY\r\n\r\nOK\r\n",
            "AT+CSQ" => "\r\n+CSQ: 21,99\r\n\r\nOK\r\n",
            "AT+CEREG?" if self.deny => "\r\n+CEREG: 0,3\r\n\r\nOK\r\n",
            "AT+CEREG?" if !self.registered => {
                self.registered = !self.searching;
                "\r\n+CEREG: 0,2\r\n\r\nOK\r\n"
            }
            "AT+CEREG?" => "\r\n+CEREG: 0,1\r\n\r\nOK\r\n",
            _ if self.registered && line == self.profile.context => {
                self.apn = true;
                OK
            }
            "ATD*99#" if self.apn && self.no_dial => "\r\nNO CARRIER\r\n",
            "ATD*99#" if self.apn => {
                self.ppp = Some(Ppp::new(self.profile));
                self.delay_reply = self.late_connect;
                "\r\nCONNECT\r\n"
            }
            "AT+CGNSPWR=1" => {
                self.gnss = true;
                OK
            }
            "AT+CGNSPWR=0" => {
                self.gnss = false;
                self.fix = false;
                OK
            }
            "AT+SGPIO=0,4,1,1" | "AT+SGPIO=0,4,1,0" => OK,
            "AT+CGNSINF" if self.gnss && !self.fix => {
                self.fix = true;
                "\r\n+CGNSINF: 1,0,,,,,,,,,,,,,,,,,,,\r\n\r\nOK\r\n"
            }
            "AT+CGNSINF" if self.gnss => {
                if self.notify {
                    self.tx.extend(b"\r\n+CMTI: \"SM\",0\r\n");
                    self.ring = self.ri;
                }
                "\r\n+CGNSINF: 1,1,20261201000000.000,35.681236,139.767125,9.500,1.20,0.00,1,,0.9,1.2,1.0,,12,8,,,41,,\r\n\r\nOK\r\n"
            }
            "AT+CFGRI=1" | "AT+CFGRI=0" => {
                self.ri = line.ends_with('1');
                OK
            }
            "AT+CNMI=2,1,0,0,0" | "AT+CNMI=0,0,0,0,0" => {
                self.notify = line.starts_with("AT+CNMI=2");
                OK
            }
            "AT+CMGF=0" => {
                self.pdu = true;
                OK
            }
            "AT+CMGS=10" if self.pdu && !self.no_sim => {
                self.submit = true;
                "\r\n> "
            }
            "AT+CMGL=0,1" if self.pdu => {
                // An unsupported binary record precedes a valid UCS-2 message.
                self.tx.extend(b"\r\n+CMGL: 7,0,,19\r\n");
                self.tx.extend(BINARY.as_bytes());
                if !self.deleted {
                    self.tx.extend(b"\r\n+CMGL: 0,0,,19\r\n");
                    self.tx.extend(DELIVER.as_bytes());
                }
                "\r\n\r\nOK\r\n"
            }
            "AT+CMGR=0,1" | "AT+CMGR=7,1"
                if self.pdu && (!self.deleted || line == "AT+CMGR=7,1") =>
            {
                self.tx.extend(b"\r\n+CMGR: 0,,19\r\n");
                let pdu = if line == "AT+CMGR=7,1" {
                    BINARY
                } else {
                    DELIVER
                };
                self.tx.extend(pdu.as_bytes());
                "\r\n\r\nOK\r\n"
            }
            "AT+CMGD=0" if !self.deleted => {
                self.deleted = true;
                OK
            }
            "AT+CSCLK=1" | "AT+CSCLK=0" => {
                self.sleeping = line.ends_with('1');
                OK
            }
            "AT+CPSMS=1,,,\"01000111\",\"00100100\"" => {
                self.psm = true;
                OK
            }
            "AT+CPSMS=0" => {
                self.psm = false;
                OK
            }
            // The operator grants a shorter TAU and active time than requested.
            "AT+CPSMRDP" if self.psm => "\r\n+CPSMRDP: 1,240,252000,120,144000,3600\r\n\r\nOK\r\n",
            "AT+CPSMRDP" => "\r\n+CPSMRDP: 0,0,0,0,0,0\r\n\r\nOK\r\n",
            "AT+CEDRXS=1,4,\"0010\"" => {
                self.edrx = true;
                OK
            }
            // This network declines NB-IoT eDRX even though the request is valid.
            "AT+CEDRXS=1,5,\"1010\"" | "AT+CEDRXS=0" => {
                self.edrx = false;
                OK
            }
            "AT+CEDRXRDP" if self.edrx => {
                "\r\n+CEDRXRDP: 4,\"0010\",\"0011\",\"0100\"\r\n\r\nOK\r\n"
            }
            "AT+CEDRXRDP" => "\r\n+CEDRXRDP: 0\r\n\r\nOK\r\n",
            "AT+CPOWD=1" if self.hang_shutdown => OK, // No shutdown indication.
            "AT+CPOWD=1" => {
                self.shutdown = true;
                "\r\nNORMAL POWER DOWN\r\n"
            }
            _ => ERROR,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn independent_identities_and_apns_survive_power_cycles() {
        let mut primary = crate::Wing::default();
        let mut aux = crate::Wing::default();
        aux.pins.pins.insert("AUXILIARY".into(), 1);
        for _ in 0..2 {
            primary.reset_modem();
            aux.reset_modem();
            let a = &mut primary.modem;
            let b = &mut aux.modem;
            assert_ne!(a.answer("AT+CGSN"), b.answer("AT+CGSN"));
            assert_eq!(
                a.answer("AT+CGMR"),
                "\r\nRevision:1951B02SIM7080\r\n\r\nOK\r\n"
            );
            assert!(b.answer("AT+CGMR").contains("1951B02SIM7080-AUX"));
            a.registered = true;
            b.registered = true;
            assert_eq!(a.answer("AT+CGDCONT=1,\"IP\",\"aux.apn\""), ERROR);
            assert_eq!(b.answer("AT+CGDCONT=1,\"IP\",\"test.apn\""), ERROR);
            assert_eq!(a.answer("AT+CGDCONT=1,\"IP\",\"test.apn\""), OK);
            assert_eq!(b.answer("ATD*99#"), ERROR);
            assert_eq!(b.answer("AT+CGDCONT=1,\"IP\",\"aux.apn\""), OK);
            assert_eq!(a.answer("ATD*99#"), "\r\nCONNECT\r\n");
            assert_eq!(b.answer("ATD*99#"), "\r\nCONNECT\r\n");
        }
    }

    #[test]
    fn rejects_unexpected_commands_and_does_not_dial_early() {
        let mut m = Modem::default();
        m.receive(b"ATE0\rAT+TYPO\rATD*99#\r");
        assert_eq!(
            m.tx.into_iter().collect::<Vec<_>>(),
            format!("ATE0\r{OK}{ERROR}{ERROR}").as_bytes()
        );
        assert!(m.ppp.is_none());
    }

    #[test]
    fn sms_requires_a_prompt_and_can_be_cancelled() {
        let mut m = Modem::default();
        m.receive(b"ATE0\rAT+CMGF=0\rAT+CMGS=10\r");
        assert!(m.submit);
        m.tx.clear();
        m.receive(b"partial\x1bAT\r");
        assert_eq!(
            m.tx.into_iter().collect::<Vec<_>>(),
            format!("{OK}{OK}").as_bytes()
        );
    }
}
