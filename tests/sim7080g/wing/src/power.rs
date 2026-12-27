//! Behavioral model of JP1, U7 and PWRKEY. All times are emulated milliseconds.
//! The modem and the boost latch can both outlive a host reset.

#[derive(Default)]
pub struct Power {
    pub running: bool,
    pub bypass: bool,
    pub header: bool,
    boost_since: Option<u64>,
    key_since: Option<u64>,
    last: Option<(bool, bool)>,
    now: u64,
}

impl Power {
    pub fn sample(&mut self, key: bool, clock: bool, header: bool, now: u64) {
        self.header = header;
        if now < self.now {
            // Chip reset releases the pads. The fixture reports a floating
            // GPIO high even though D11 has an external pull-down on the Wing.
            self.last = None;
            self.key_since = None;
            self.boost_since = self.boost_since.map(|_| 0);
        }
        self.now = now;
        let Some((old_key, old_clock)) = self.last.replace((key, clock)) else {
            return;
        };

        if !self.bypass && clock && !old_clock && now > 350 {
            // U7 samples D10 only on the rising edge of D11.
            self.boost_since = key.then_some(now);
            if !key {
                self.running = false;
            }
        }
        if key && !old_key {
            let stable = self.bypass || self.boost_since.is_some_and(|t| now >= t + 20);
            self.key_since = stable.then_some(now);
        } else if !key && old_key {
            if let Some(start) = self.key_since.take() {
                let width = now - start;
                if width >= 12_600 {
                    self.running = false;
                } else if width >= if self.running { 1_200 } else { 1_000 } {
                    self.running = !self.running;
                }
            }
        }
    }

    pub fn visible(&self) -> bool {
        self.running && self.header
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boost_needs_a_clock_stable_vbat_and_a_separate_key_pulse() {
        let mut p = Power::default();
        p.sample(false, false, true, 0);
        p.sample(true, true, true, 350);
        p.sample(false, false, true, 351);
        assert!(p.boost_since.is_none());
        p.sample(true, false, true, 360);
        p.sample(true, true, true, 361);
        p.sample(false, false, true, 362);
        p.sample(true, false, true, 370);
        p.sample(false, false, true, 1_400);
        assert!(!p.running);
        p.sample(true, false, true, 1_500);
        p.sample(false, false, true, 2_500);
        assert!(p.visible());
        p.sample(true, true, false, 0);
        assert!(p.running && !p.visible());
        p.sample(false, false, true, 40);
        assert!(p.visible());
        p.sample(false, true, true, 400);
        assert!(!p.running);
    }

    #[test]
    fn bypass_ignores_the_latch() {
        let mut p = Power {
            bypass: true,
            ..Default::default()
        };
        p.sample(false, false, true, 0);
        p.sample(true, false, true, 50);
        p.sample(false, false, true, 1_050);
        p.sample(false, true, true, 1_060);
        assert!(p.running);
    }
}
