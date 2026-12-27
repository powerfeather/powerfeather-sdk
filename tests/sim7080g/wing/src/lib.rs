//! ESP32-S3 PowerFeather and SIM7080G Wing fixture for esp-emu.
//! The names TX and RX on the board file are from the modem's perspective.

use esp_part::prelude::*;
mod power;
use power::Power;

#[derive(Default)]
struct Wing {
    pins: PartConfig,
    power: Power,
    last_status: Option<bool>,
    line: Vec<u8>,
    reply: Vec<u8>,
}

impl Device for Wing {
    const NAME: &'static str = "sim7080g";
    const ON_MESSAGE: bool = true;

    fn configure(&mut self, config: &PartConfig) {
        self.pins = config.clone();
        self.power.bypass = !config.pins.contains_key("CLK");
    }

    fn claims(&self) -> Vec<Claim> {
        let p = &self.pins.pins;
        let clk = p.get("CLK").map_or(0, |pin| 1u64 << pin);
        vec![
            serial(Some(p["TX"]), Some(p["RX"])),
            watches((1 << p["PWRKEY"]) | clk | (1 << p["EN_3V3"])),
            drives((1 << p["STATUS"]) | (1 << p["RI"]) | (1 << p["CTS"])),
        ]
    }

    fn on_pins(&mut self, levels: u64, now_ns: u64) {
        let high = |pin: &str| {
            self.pins
                .pins
                .get(pin)
                .is_some_and(|p| levels & (1 << p) != 0)
        };
        self.power.sample(
            high("PWRKEY"),
            high("CLK"),
            high("EN_3V3"),
            now_ns / 1_000_000,
        );
    }

    fn on_uart(&mut self, data: &[u8]) {
        if !self.power.visible() {
            return;
        }
        for &byte in data {
            match byte {
                b'\r' => {
                    let response: &[u8] = match &self.line[..] {
                        b"AT" | b"ATE0" => b"\r\nOK\r\n",
                        b"AT+CGMM" => b"\r\nSIM7080G\r\n\r\nOK\r\n",
                        _ => b"\r\nERROR\r\n",
                    };
                    self.reply.extend_from_slice(response);
                    self.line.clear();
                }
                b'\n' => (),
                _ => self.line.push(byte),
            }
        }
    }

    fn poll(&mut self, now_ns: u64) -> Option<EmulatorMessage> {
        let visible = self.power.visible();
        if self.last_status != Some(visible) {
            self.last_status = Some(visible);
            return Some(drive(self.pins.pins["STATUS"], visible, now_ns));
        }
        if !self.reply.is_empty() {
            return Some(transmit(&std::mem::take(&mut self.reply), now_ns));
        }
        None
    }
}

esp_part::export_part!(Wing, buffer = 4096);
