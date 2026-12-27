//! ESP32-S3 PowerFeather and SIM7080G Wing fixture for esp-emu.
//! The names TX and RX on the board file are from the modem's perspective.

use esp_part::prelude::*;
mod cmux;
mod modem;
mod power;
mod ppp;
use modem::Modem;
use power::Power;

// Each part keeps its identity and carrier across modem power cycles.
#[derive(Clone, Copy)]
struct Profile {
    firmware: &'static str,
    imei: &'static str,
    context: &'static str,
    client: [u8; 4],
    peer: [u8; 4],
    dns_question: &'static [u8],
}

const PRIMARY: Profile = Profile {
    firmware: "\r\nRevision:1951B02SIM7080\r\n\r\nOK\r\n",
    imei: "\r\n359123456789012\r\n\r\nOK\r\n",
    context: "AT+CGDCONT=1,\"IP\",\"test.apn\"",
    client: [192, 0, 2, 2],
    peer: [192, 0, 2, 1],
    dns_question: b"\x04echo\x04test\0\0\x01\0\x01",
};

const AUXILIARY: Profile = Profile {
    firmware: "\r\nRevision:1951B02SIM7080-AUX\r\n\r\nOK\r\n",
    imei: "\r\n867530912345673\r\n\r\nOK\r\n",
    context: "AT+CGDCONT=1,\"IP\",\"aux.apn\"",
    client: [198, 51, 100, 2],
    peer: [198, 51, 100, 1],
    dns_question: b"\x03aux\x04test\0\0\x01\0\x01",
};

impl Default for Profile {
    fn default() -> Self {
        PRIMARY
    }
}

#[derive(Default)]
struct Wing {
    pins: PartConfig,
    power: Power,
    modem: Modem,
    dtr: bool,
    last_status: Option<bool>,
    last_ri: Option<bool>,
    ri_until: u64,
    power_down: Option<u64>,
    next_byte: u64,
    last_poll: u64,
    jumpers: u64,
    pending_jumpers: u64,
}

impl Wing {
    fn reset_modem(&mut self) {
        // Optional fault jumpers have no electrical claims on the host.
        let p = &self.pins.pins;
        self.modem = Modem::default();
        if p.contains_key("AUXILIARY") {
            self.modem.profile = AUXILIARY;
        }
        self.modem.no_sim = p.contains_key("NO_SIM");
        self.modem.hang_shutdown = p.contains_key("HANG_SHUTDOWN");
        self.modem.deny = p.contains_key("DENIED");
        self.modem.no_dial = p.contains_key("NO_CARRIER");
        self.modem.searching = p.contains_key("SEARCHING");
        self.modem.late_connect = p.contains_key("LATE_CONNECT");
        self.ri_until = 0;
        self.power_down = None;
    }
}

impl Device for Wing {
    const NAME: &'static str = "sim7080g";
    const ON_MESSAGE: bool = true;

    fn configure(&mut self, config: &PartConfig) {
        self.pins = config.clone();
        self.power.bypass = !config.pins.contains_key("CLK");
        // Test inputs are separate from the Wing wiring. They tell the
        // firmware what to assert without occupying the UART under test.
        self.jumpers = config
            .pins
            .iter()
            .filter(|(name, _)| name.starts_with("TEST_"))
            .fold(0, |mask, (_, pin)| mask | (1u64 << pin));
        self.pending_jumpers = self.jumpers;
        self.reset_modem();
    }

    fn claims(&self) -> Vec<Claim> {
        let p = &self.pins.pins;
        let clk = p
            .get("CLK")
            .or_else(|| p.get("PROBE_CLK"))
            .map_or(0, |pin| 1u64 << pin);
        vec![
            serial(Some(p["TX"]), Some(p["RX"])),
            watches((1 << p["PWRKEY"]) | clk | (1 << p["EN_3V3"]) | (1 << p["DTR"])),
            drives((1 << p["STATUS"]) | (1 << p["RI"]) | (1 << p["CTS"]) | self.jumpers),
        ]
    }

    fn on_pins(&mut self, levels: u64, now_ns: u64) {
        let high = |pin: &str| {
            self.pins
                .pins
                .get(pin)
                .is_some_and(|p| levels & (1 << p) != 0)
        };
        self.dtr = high("DTR");
        let was_running = self.power.running;
        self.power.sample(
            high("PWRKEY"),
            high("CLK"),
            high("EN_3V3"),
            now_ns / 1_000_000,
        );
        if was_running && !self.power.running {
            self.reset_modem();
        } else if !was_running && self.power.running {
            self.modem.booting = true;
        }
    }

    fn on_uart(&mut self, data: &[u8]) {
        if self.power.visible() && !(self.modem.sleeping && self.dtr) {
            self.modem.receive(data);
        }
    }

    fn poll(&mut self, now_ns: u64) -> Option<EmulatorMessage> {
        if now_ns < self.last_poll {
            self.next_byte = 0;
            self.ri_until = self.ri_until.saturating_sub(self.last_poll);
            self.power_down = self.power_down.map(|t| t.saturating_sub(self.last_poll));
            self.last_status = None;
            self.last_ri = None;
            self.pending_jumpers = self.jumpers;
        }
        self.last_poll = now_ns;
        if self.pending_jumpers != 0 {
            let pin = self.pending_jumpers.trailing_zeros();
            self.pending_jumpers &= !(1 << pin);
            return Some(drive(pin, false, now_ns));
        }
        if self.modem.shutdown && self.modem.tx.is_empty() {
            let at = self.power_down.get_or_insert(now_ns + 120_000_000);
            if now_ns >= *at {
                self.power.running = false;
                self.reset_modem();
            }
        }
        if std::mem::take(&mut self.modem.ring) {
            self.ri_until = now_ns + 120_000_000;
        }
        if std::mem::take(&mut self.modem.delay_reply) {
            self.next_byte = now_ns + 4_500_000_000;
        }
        let visible = self.power.visible();
        if self.last_status != Some(visible) {
            self.last_status = Some(visible);
            return Some(drive(self.pins.pins["STATUS"], visible, now_ns));
        }
        let ri = !visible || now_ns >= self.ri_until;
        if self.last_ri != Some(ri) {
            self.last_ri = Some(ri);
            return Some(drive(self.pins.pins["RI"], ri, now_ns));
        }
        if visible && !self.modem.tx.is_empty() && self.next_byte <= now_ns {
            // Pace short, fragmented UART responses at 115200 8N1.
            let tx = &mut self.modem.tx;
            let mut count = tx.len().min(32);
            // A final status can cross a UART read boundary, even if the
            // preceding PPP Terminate-Ack happened to fit in the same read.
            if tx.make_contiguous().ends_with(b"NO CARRIER\r\n") {
                count = count.min(tx.len() - 3);
            }
            self.next_byte = now_ns + count as u64 * 86_806;
            let bytes: Vec<_> = tx.drain(..count).collect();
            return Some(transmit(&bytes, now_ns));
        }
        None
    }
}

esp_part::export_part!(Wing, buffer = 4096);
