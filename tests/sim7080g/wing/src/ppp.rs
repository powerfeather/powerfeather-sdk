//! In-memory PPP peer for DNS, UDP echo and the guest's HTTPS test.
//! No packets leave the simulator.

use crate::Profile;

const LCP: u16 = 0xc021;
const IPCP: u16 = 0x8021;
const IPV4: u16 = 0x0021;

const REQUEST: u8 = 1;
const ACK: u8 = 2;
const NAK: u8 = 3;
const REJECT: u8 = 4;

#[derive(Default)]
pub(crate) struct Ppp {
    profile: Profile,
    frame: Vec<u8>,
    escaped: bool,
    discard: bool,
    lcp: Negotiation,
    ipcp: Negotiation,
    pub(crate) terminated: bool,
}

#[derive(Default)]
struct Negotiation {
    requested: bool,
    local_acked: bool,
    remote_acked: bool,
}

impl Negotiation {
    fn open(&self) -> bool {
        self.local_acked && self.remote_acked
    }
}

impl Ppp {
    pub(crate) fn new(profile: Profile) -> Self {
        Self {
            profile,
            ..Self::default()
        }
    }

    pub(crate) fn is_up(&self) -> bool {
        self.lcp.open() && self.ipcp.open()
    }

    pub(crate) fn receive(&mut self, bytes: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        // lwIP can share a flag between frames or omit the first leading flag.
        for &byte in bytes {
            if byte == 0x7e {
                if !self.discard && !self.escaped && self.frame.len() >= 6 {
                    let frame = std::mem::take(&mut self.frame);
                    let (body, crc) = frame.split_at(frame.len() - 2);
                    if body.starts_with(&[0xff, 3]) && crc == fcs(body).to_le_bytes() {
                        self.packet(&body[2..], &mut out);
                    }
                }
                self.frame.clear();
                self.discard = false;
                self.escaped = false;
            } else if !self.discard {
                if self.escaped {
                    self.frame.push(byte ^ 0x20);
                    self.escaped = false;
                } else if byte == 0x7d {
                    self.escaped = true;
                } else if byte >= 0x20 {
                    // Default async control character map (RFC 1662).
                    self.frame.push(byte);
                }
                // Default MRU plus address, control, protocol and FCS.
                if self.frame.len() > 1506 {
                    self.discard = true;
                }
            }
        }
        out
    }

    fn packet(&mut self, packet: &[u8], out: &mut Vec<u8>) {
        let protocol = word(packet);
        let data = &packet[2..];
        match protocol {
            IPV4 if self.is_up() => {
                if let Some(reply) = ip_reply(&self.profile, data) {
                    send(out, IPV4, &reply);
                }
                return;
            }
            LCP => {}
            IPCP if self.lcp.open() => {}
            IPV4 | IPCP => return,
            _ if self.lcp.open() => {
                // Protocol-Reject, e.g. for IPv6CP on dual-stack clients.
                control(out, LCP, 8, 1, &packet[..packet.len().min(1496)]);
                return;
            }
            _ => return,
        }

        if data.len() < 4 || word(&data[2..]) as usize != data.len() {
            return;
        }
        let (code, id, options) = (data[0], data[1], &data[4..]);
        let [a, b, c, d] = self.profile.peer;
        let address = [3, 6, a, b, c, d];
        let (state, ours): (&mut Negotiation, &[u8]) = if protocol == LCP {
            if code == REQUEST || code == 5 {
                self.ipcp = Negotiation::default();
            }
            (&mut self.lcp, &[])
        } else {
            (&mut self.ipcp, &address)
        };
        match code {
            REQUEST => {
                let Some((answer, payload)) = configure(&self.profile, protocol, options) else {
                    return;
                };
                if !state.requested || state.open() {
                    state.requested = true;
                    state.local_acked = false;
                    control(out, protocol, REQUEST, 1, ours);
                }
                state.remote_acked = answer == ACK;
                control(out, protocol, answer, id, &payload);
            }
            ACK if state.requested && id == 1 && options == ours => state.local_acked = true,
            5 => {
                self.terminated = protocol == LCP;
                *state = Negotiation::default();
                control(out, protocol, 6, id, &[]); // Terminate-Ack
            }
            9 if protocol == LCP && state.open() && options.len() >= 4 => {
                // Echo-Reply. We didn't negotiate a magic number.
                let mut reply = options.to_vec();
                reply[..4].fill(0);
                control(out, LCP, 10, id, &reply);
            }
            _ => {}
        }
    }
}

fn configure(profile: &Profile, protocol: u16, options: &[u8]) -> Option<(u8, Vec<u8>)> {
    let mut reject = Vec::new();
    let mut nak = Vec::new();
    let mut has_address = false;
    let mut rest = options;
    while !rest.is_empty() {
        let length = *rest.get(1)? as usize;
        if length < 2 || length > rest.len() {
            return None;
        }
        let (opt, tail) = rest.split_at(length);
        rest = tail;
        match (protocol, opt[0], length) {
            // MRU, async map, magic number. Leave compression disabled.
            (LCP, 1, 4) | (LCP, 2 | 5, 6) => {}
            (IPCP, kind @ (3 | 129 | 131), 6) => {
                has_address |= kind == 3;
                let address = if kind == 3 {
                    profile.client
                } else {
                    profile.peer
                };
                if opt[2..] != address {
                    nak.extend([kind, 6]);
                    nak.extend(address);
                }
            }
            _ => reject.extend_from_slice(opt),
        }
    }
    if protocol == IPCP && !has_address {
        nak.extend([3, 6]);
        nak.extend(profile.client);
    }
    if !reject.is_empty() {
        Some((REJECT, reject))
    } else if !nak.is_empty() {
        Some((NAK, nak))
    } else {
        Some((ACK, options.to_vec()))
    }
}

fn control(out: &mut Vec<u8>, protocol: u16, code: u8, id: u8, data: &[u8]) {
    let mut packet = vec![code, id];
    packet.extend((4 + data.len() as u16).to_be_bytes());
    packet.extend_from_slice(data);
    send(out, protocol, &packet);
}

fn send(out: &mut Vec<u8>, protocol: u16, data: &[u8]) {
    let mut packet = vec![0xff, 3];
    packet.extend(protocol.to_be_bytes());
    packet.extend_from_slice(data);
    packet.extend(fcs(&packet).to_le_bytes());
    out.push(0x7e);
    for b in packet {
        if b < 0x20 || b == 0x7d || b == 0x7e {
            out.extend([0x7d, b ^ 0x20]);
        } else {
            out.push(b);
        }
    }
    out.push(0x7e);
}

fn fcs(bytes: &[u8]) -> u16 {
    let mut crc = 0xffff;
    for &byte in bytes {
        crc ^= byte as u16;
        for _ in 0..8 {
            crc = (crc >> 1) ^ if crc & 1 != 0 { 0x8408 } else { 0 };
        }
    }
    !crc
}

fn word(bytes: &[u8]) -> u16 {
    u16::from_be_bytes([bytes[0], bytes[1]])
}

fn checksum(bytes: &[u8], mut sum: u32) -> u16 {
    for pair in bytes.chunks(2) {
        sum += u16::from_be_bytes([pair[0], pair.get(1).copied().unwrap_or(0)]) as u32;
    }
    while sum > 0xffff {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    !(sum as u16)
}

fn transport_checksum(ip: &[u8]) -> u16 {
    // IPv4 pseudo-header addresses followed by the UDP or TCP segment.
    checksum(&ip[12..], ip[9] as u32 + (ip.len() - 20) as u32)
}

fn ip_reply(profile: &Profile, ip: &[u8]) -> Option<Vec<u8>> {
    // Only unfragmented IPv4 without options, addressed to this peer.
    if ip.len() < 28
        || ip[0] != 0x45
        || word(&ip[2..]) as usize != ip.len()
        || word(&ip[6..]) & !0x4000 != 0
        || ip[8] == 0
        || checksum(&ip[..20], 0) != 0
        || ip[12..16] != profile.client
        || ip[16..20] != profile.peer
    {
        return None;
    }
    if ip[9] == 6 {
        let tcp = &ip[20..];
        let header_len = usize::from(tcp.get(12)? >> 4) * 4;
        if !(20..=tcp.len()).contains(&header_len)
            || !matches!((word(tcp), word(&tcp[2..])), (443, 1024..) | (1024.., 443))
            || transport_checksum(ip) != 0
        {
            return None;
        }
        // Both TLS endpoints run in the guest. Swap only the addresses so
        // each socket sees the PPP peer. Both checksums stay valid.
        let mut reply = ip.to_vec();
        reply[12..20].rotate_left(4);
        return Some(reply);
    }
    if ip[9] != 17
        || word(&ip[24..]) as usize != ip.len() - 20
        || (word(&ip[26..]) != 0 && transport_checksum(ip) != 0)
    {
        return None;
    }
    let mut reply = ip.to_vec();
    match word(&ip[22..]) {
        7 => {} // Echo the entire UDP payload, including any binary data.
        53 => {
            // One IN A question, with the answer name pointing to the question.
            let dns = &mut reply[28..];
            if !dns.get(12..)?.eq_ignore_ascii_case(profile.dns_question)
                || dns[2] & 0xf8 != 0
                || word(&dns[4..]) != 1
            {
                return None;
            }
            dns[2] |= 0x84; // response, authoritative
            dns[3..12].copy_from_slice(&[0, 0, 1, 0, 1, 0, 0, 0, 0]);
            reply.extend([0xc0, 12, 0, 1, 0, 1, 0, 0, 0, 30, 0, 4]);
            reply.extend(profile.peer);
        }
        _ => return None,
    }
    reply[12..20].rotate_left(4);
    reply[20..24].rotate_left(2);
    set_checksums(&mut reply);
    Some(reply)
}

fn set_checksums(ip: &mut [u8]) {
    let length = ip.len() as u16;
    ip[2..4].copy_from_slice(&length.to_be_bytes());
    ip[24..26].copy_from_slice(&(length - 20).to_be_bytes());
    ip[10..12].fill(0);
    ip[26..28].fill(0);
    let header = checksum(&ip[..20], 0);
    let udp = match transport_checksum(ip) {
        0 => 0xffff,
        value => value,
    };
    ip[10..12].copy_from_slice(&header.to_be_bytes());
    ip[26..28].copy_from_slice(&udp.to_be_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{AUXILIARY, PRIMARY};

    fn datagram(profile: &Profile, port: u8, payload: &[u8]) -> Vec<u8> {
        let mut ip = vec![0x45, 0, 0, 0, 0, 1, 0, 0, 64, 17, 0, 0];
        ip.extend(profile.client);
        ip.extend(profile.peer);
        ip.extend([0xc0, 1, 0, port, 0, 0, 0, 0]);
        ip.extend_from_slice(payload);
        set_checksums(&mut ip);
        ip
    }

    #[test]
    fn negotiates_both_directions_before_echoing_binary_data() {
        assert_eq!(fcs(b"123456789"), 0x906e);
        let mut ppp = Ppp::default();
        let mut request = Vec::new();
        let mut expected = Vec::new();
        control(&mut request, LCP, REQUEST, 42, &[7, 2]);
        control(&mut expected, LCP, REQUEST, 1, &[]);
        control(&mut expected, LCP, REJECT, 42, &[7, 2]);
        assert_eq!(ppp.receive(&request), expected);

        request.clear();
        expected.clear();
        control(&mut request, LCP, ACK, 1, &[]);
        control(&mut request, LCP, REQUEST, 43, &[]);
        control(&mut request, IPCP, REQUEST, 12, &[3, 6, 0, 0, 0, 0]);
        control(&mut expected, LCP, ACK, 43, &[]);
        control(&mut expected, IPCP, REQUEST, 1, &[3, 6, 192, 0, 2, 1]);
        control(&mut expected, IPCP, NAK, 12, &[3, 6, 192, 0, 2, 2]);
        assert_eq!(ppp.receive(&request), expected);

        request.clear();
        control(&mut request, IPCP, REQUEST, 13, &[3, 6, 192, 0, 2, 2]);
        control(&mut request, IPCP, ACK, 2, &[3, 6, 192, 0, 2, 1]);
        ppp.receive(&request);
        assert!(!ppp.is_up());
        let mut ip = datagram(&PRIMARY, 7, &[0, 0x7d, 0x7e, 0xff, 42]);
        let mut udp = Vec::new();
        send(&mut udp, IPV4, &ip);
        assert!(ppp.receive(&udp).is_empty());

        request.clear();
        control(&mut request, IPCP, ACK, 1, &[3, 6, 192, 0, 2, 1]);
        ppp.receive(&request);
        assert!(ppp.is_up());
        // Swapping endpoints preserves both Internet checksums.
        ip[12..20].rotate_left(4);
        ip[20..24].rotate_left(2);
        expected.clear();
        send(&mut expected, IPV4, &ip);
        let reply: Vec<_> = udp.chunks(1).flat_map(|b| ppp.receive(b)).collect();
        assert_eq!(reply, expected);
        udp[1] ^= 1;
        assert!(ppp.receive(&udp).is_empty());
    }

    #[test]
    fn auxiliary_network_rejects_cross_routed_packets_and_names() {
        let options = [3, 6, 0, 0, 0, 0, 129, 6, 0, 0, 0, 0];
        assert_eq!(
            configure(&AUXILIARY, IPCP, &options),
            Some((NAK, vec![3, 6, 198, 51, 100, 2, 129, 6, 198, 51, 100, 1]))
        );
        let udp = datagram(&AUXILIARY, 7, b"aux");
        let reply = ip_reply(&AUXILIARY, &udp).unwrap();
        assert_eq!(&reply[12..20], &[198, 51, 100, 1, 198, 51, 100, 2]);
        assert_eq!(&reply[28..], b"aux");
        assert!(ip_reply(&PRIMARY, &udp).is_none());
        assert!(ip_reply(&AUXILIARY, &datagram(&PRIMARY, 7, b"aux")).is_none());

        let mut query = b"ab\x01\0\0\x01\0\0\0\0\0\0".to_vec();
        query.extend(b"\x03aux\x04test\0\0\x01\0\x01");
        let answer = ip_reply(&AUXILIARY, &datagram(&AUXILIARY, 53, &query)).unwrap();
        assert!(answer.ends_with(&[198, 51, 100, 1]));
        assert!(ip_reply(&PRIMARY, &datagram(&PRIMARY, 53, &query)).is_none());
        query.truncate(12);
        query.extend(PRIMARY.dns_question);
        assert!(ip_reply(&AUXILIARY, &datagram(&AUXILIARY, 53, &query)).is_none());
    }

    #[test]
    fn answers_only_the_test_name() {
        let mut query = datagram(
            &PRIMARY,
            53,
            b"ab\x01\0\0\x01\0\0\0\0\0\0\x04Echo\x04Test\0\0\x01\0\x01",
        );
        let answer = ip_reply(&PRIMARY, &query).unwrap();
        assert_eq!(&answer[28..36], b"ab\x85\0\0\x01\0\x01");
        assert!(answer.ends_with(&PRIMARY.peer));
        assert_eq!(transport_checksum(&answer), 0);
        assert_eq!(checksum(&answer[..20], 0), 0);
        query[41] = b'X';
        set_checksums(&mut query);
        assert!(ip_reply(&PRIMARY, &query).is_none());
    }

    #[test]
    fn reflects_only_valid_https_segments() {
        let segment = |src: u16, dst: u16, offset: u8| {
            let mut ip = vec![0x45, 0, 0, 40, 0, 1, 0x40, 0, 64, 6, 0, 0];
            ip.extend(PRIMARY.client);
            ip.extend(PRIMARY.peer);
            ip.extend(src.to_be_bytes());
            ip.extend(dst.to_be_bytes());
            ip.extend([0, 0, 0, 1, 0, 0, 0, 0, offset, 2, 8, 0, 0, 0, 0, 0]);
            let header = checksum(&ip[..20], 0);
            let tcp = transport_checksum(&ip);
            ip[10..12].copy_from_slice(&header.to_be_bytes());
            ip[36..38].copy_from_slice(&tcp.to_be_bytes());
            ip
        };
        for (src, dst) in [(49152, 443), (443, 49152)] {
            let mut ip = segment(src, dst, 0x50);
            let reflected = ip_reply(&PRIMARY, &ip).unwrap();
            assert_eq!(&reflected[12..16], &PRIMARY.peer);
            assert_eq!(&reflected[16..20], &PRIMARY.client);
            assert_eq!(&reflected[20..], &ip[20..]);
            assert_eq!(transport_checksum(&reflected), 0);
            assert!(ip_reply(&PRIMARY, &reflected).is_none());
            ip[25] ^= 1;
            assert!(ip_reply(&PRIMARY, &ip).is_none());
        }
        assert!(ip_reply(&PRIMARY, &segment(49152, 80, 0x50)).is_none());
        assert!(ip_reply(&PRIMARY, &segment(49152, 443, 0x60)).is_none());
    }
}
