//! A multiplayer host's small state (a plugin's settings) kept in step on its clients, over a
//! message channel of the plugin's own (`steamnet` on Windows). Platform independent.
//!
//! A client says hello to the host until the host answers; the host answers each hello with its
//! state and sends the state again to everyone who said hello whenever it changes. A host without
//! the plugin never answers, so its clients keep their own state.
//!
//! A hello carries the client's capabilities (one byte each): the host sends extra streams (such
//! as `motion_frame`, on another channel) only to clients that have them.

/// What this game is in the session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// Single player, menu, or a client that does not know its host yet.
    Off,
    Host,
    /// A client of the host with this SteamID64.
    Client(u64),
}

/// Messages to and from other players, by SteamID64.
pub trait Transport {
    /// Whether the game still has a live session with this peer.
    fn connected(&self, peer: u64) -> bool;
    /// Sends `data` to `to` if the game has a session with it; false if not sent.
    fn send(&mut self, to: u64, data: &[u8]) -> bool;
    /// Messages that arrived since the last call: (sender, data).
    fn receive(&mut self) -> Vec<(u64, Vec<u8>)>;
}

const MAGIC: [u8; 2] = *b"SW";
const VERSION: u8 = 1;
const HELLO: u8 = 1;
const STATE: u8 = 2;
const MOTION: u8 = 3;
const GLOAD: u8 = 4;
const FLEX: u8 = 5;
/// Hello every second until the host answers (it may still be loading the world), then rarely: a
/// host that restarted its plugin has forgotten who said hello.
const HELLO_FAST_MS: u64 = 1000;
const HELLO_FAST_TRIES: u32 = 30;
const HELLO_SLOW_MS: u64 = 30_000;
const STATE_RETRY_MS: u64 = 1_000;

fn frame(kind: u8, payload: &[u8]) -> Vec<u8> {
    [&MAGIC[..], &[VERSION, kind], payload].concat()
}

fn parse(m: &[u8]) -> Option<(u8, &[u8])> {
    // A newer peer's version is not understood: ignored.
    match m {
        [a, b, VERSION, kind, rest @ ..] if [*a, *b] == MAGIC => Some((*kind, rest)),
        _ => None,
    }
}

#[derive(Debug)]
struct Client {
    id: u64,
    caps: Vec<u8>,
    pending: bool,
}

#[derive(Debug, Default)]
pub struct HostSync {
    role: Option<Role>,
    clients: Vec<Client>,
    /// Latest settings, with delivery tracked per client.
    state: Option<Vec<u8>>,
    retry_ms: u64,
    /// Client: the host answered.
    answered: bool,
    hellos: u32,
    next_hello_ms: u64,
}

/// What a poll did, for the log.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Polled {
    /// Client: the host's state, when a new message brought it.
    pub state: Option<Vec<u8>>,
    /// Host: clients that said hello for the first time.
    pub new_clients: Vec<u64>,
    /// Host: clients sent updated settings, including retries.
    pub broadcast: usize,
    /// Messages ignored (not from the host, malformed, or another version).
    pub ignored: usize,
    /// Client: a hello went to the host.
    pub hello: bool,
}

impl HostSync {
    pub const fn new() -> Self {
        HostSync { role: None, clients: Vec::new(), state: None, retry_ms: 0, answered: false, hellos: 0, next_hello_ms: 0 }
    }

    /// Clients the host sends to.
    pub fn clients(&self) -> Vec<u64> {
        self.clients.iter().map(|c| c.id).collect()
    }

    /// Clients whose hello listed capability `cap`.
    pub fn clients_with(&self, cap: u8) -> Vec<u64> {
        self.clients.iter().filter(|c| c.caps.contains(&cap)).map(|c| c.id).collect()
    }

    /// Call often from one thread. `state`: this game's own state (sent when it is the host);
    /// `caps`: its capabilities (sent in hellos when it is a client).
    pub fn poll(&mut self, t: &mut impl Transport, role: Role, now_ms: u64, state: &[u8], caps: &[u8]) -> Polled {
        if self.role != Some(role) {
            *self = HostSync { role: Some(role), ..HostSync::new() };
        }
        let mut out = Polled::default();
        let msgs = t.receive();
        match role {
            Role::Off => out.ignored = msgs.len(),
            Role::Host => {
                self.clients.retain(|c| t.connected(c.id));
                let changed = self.state.as_deref() != Some(state);
                if changed {
                    self.state = Some(state.to_vec());
                    for c in &mut self.clients {
                        c.pending = true;
                    }
                }
                let mut msg = None;
                for (from, m) in msgs {
                    let Some((HELLO, caps)) = parse(&m) else {
                        out.ignored += 1;
                        continue;
                    };
                    let sent = t.send(from, msg.get_or_insert_with(|| frame(STATE, state)));
                    match self.clients.iter_mut().find(|c| c.id == from) {
                        Some(c) => {
                            c.caps = caps.to_vec();
                            c.pending = !sent;
                        }
                        None if sent => {
                            self.clients.push(Client { id: from, caps: caps.to_vec(), pending: false });
                            out.new_clients.push(from);
                        }
                        None => {}
                    }
                }
                // Retry the latest state for a backlogged peer without dropping its subscription.
                if changed || now_ms >= self.retry_ms {
                    for c in self.clients.iter_mut().filter(|c| c.pending) {
                        if t.send(c.id, msg.get_or_insert_with(|| frame(STATE, state))) {
                            c.pending = false;
                            out.broadcast += 1;
                        }
                    }
                    self.retry_ms = now_ms.saturating_add(STATE_RETRY_MS);
                }
            }
            Role::Client(host) => {
                if !t.connected(host) {
                    // The game can keep the same host ID while rebuilding its Steam session.
                    self.answered = false;
                    self.hellos = 0;
                    self.next_hello_ms = 0;
                    out.ignored = msgs.len();
                    return out;
                }
                for (from, m) in msgs {
                    match parse(&m) {
                        Some((STATE, s)) if from == host => {
                            self.answered = true;
                            out.state = Some(s.to_vec());
                        }
                        _ => out.ignored += 1,
                    }
                }
                if now_ms >= self.next_hello_ms {
                    if t.send(host, &frame(HELLO, caps)) {
                        self.hellos += 1;
                        out.hello = true;
                    }
                    let fast = !self.answered && self.hellos < HELLO_FAST_TRIES;
                    self.next_hello_ms = now_ms + if fast { HELLO_FAST_MS } else { HELLO_SLOW_MS };
                }
            }
        }
        out
    }
}

/// One vehicle's motion as a host sends it: per body, velocity and spin in the body's own frame
/// (m/s, rad/s; NaN: the host has none for that body), in the vehicle's body order.
pub fn motion_frame(vehicle: u32, bodies: &[[f32; 6]]) -> Vec<u8> {
    let n = bodies.len().min(u16::MAX as usize);
    let mut p = Vec::with_capacity(6 + 24 * n);
    p.extend_from_slice(&vehicle.to_le_bytes());
    p.extend_from_slice(&(n as u16).to_le_bytes());
    for b in &bodies[..n] {
        b.iter().for_each(|x| p.extend_from_slice(&x.to_le_bytes()));
    }
    frame(MOTION, &p)
}

/// `motion_frame`'s vehicle and bodies; None for anything else.
pub fn parse_motion(m: &[u8]) -> Option<(u32, Vec<[f32; 6]>)> {
    let Some((MOTION, [a, b, c, d, n0, n1, rest @ ..])) = parse(m) else { return None };
    let n = u16::from_le_bytes([*n0, *n1]) as usize;
    if rest.len() != 24 * n {
        return None;
    }
    let f = |i: usize| f32::from_le_bytes(rest[4 * i..4 * i + 4].try_into().unwrap());
    Some((u32::from_le_bytes([*a, *b, *c, *d]), (0..n).map(|k| std::array::from_fn(|j| f(6 * k + j))).collect()))
}

/// One seated player's g state as a host sends it: vision darkening, colour loss, red tint and
/// control (0..=255 each for 0..1), and whether the pilot is out cold.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GState {
    /// The player's character id (the game's own, the same on every machine).
    pub char_id: u32,
    pub dark: u8,
    pub desat: u8,
    pub red: u8,
    pub control: u8,
    pub out: bool,
}

/// The g state of every seated player that has one.
pub fn gload_frame(states: &[GState]) -> Vec<u8> {
    let n = states.len().min(u16::MAX as usize);
    let mut p = Vec::with_capacity(2 + 9 * n);
    p.extend_from_slice(&(n as u16).to_le_bytes());
    for g in &states[..n] {
        p.extend_from_slice(&g.char_id.to_le_bytes());
        p.extend_from_slice(&[g.dark, g.desat, g.red, g.control, g.out as u8]);
    }
    frame(GLOAD, &p)
}

/// `gload_frame`'s states; None for anything else.
pub fn parse_gload(m: &[u8]) -> Option<Vec<GState>> {
    let Some((GLOAD, [n0, n1, rest @ ..])) = parse(m) else { return None };
    let n = u16::from_le_bytes([*n0, *n1]) as usize;
    (rest.len() == 9 * n).then(|| {
        rest.chunks_exact(9)
            .map(|c| GState { char_id: u32::from_le_bytes([c[0], c[1], c[2], c[3]]), dark: c[4], desat: c[5], red: c[6], control: c[7], out: c[8] & 1 != 0 })
            .collect()
    })
}

/// One active wing's live aeroelastic state as a host sends it: tip bending (m), tip twist (rad),
/// flutter index (`u8` in 0.01 steps, 0..=2.55), and strain (`u8` in 0.01 steps, 0..=2.55).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlexSample {
    pub tip_h: f32,
    pub tip_alpha: f32,
    pub flutter: u8,
    pub strain: u8,
}

/// One vehicle's live wing flex states in active-wing order.
pub fn flex_frame(vehicle: u32, wings: &[FlexSample]) -> Vec<u8> {
    let n = wings.len().min(u16::MAX as usize);
    let mut p = Vec::with_capacity(6 + 10 * n);
    p.extend_from_slice(&vehicle.to_le_bytes());
    p.extend_from_slice(&(n as u16).to_le_bytes());
    for w in &wings[..n] {
        p.extend_from_slice(&w.tip_h.to_le_bytes());
        p.extend_from_slice(&w.tip_alpha.to_le_bytes());
        p.extend_from_slice(&[w.flutter, w.strain]);
    }
    frame(FLEX, &p)
}

/// `flex_frame`'s vehicle id and per-wing states; None for malformed or non-finite samples.
pub fn parse_flex(m: &[u8]) -> Option<(u32, Vec<FlexSample>)> {
    let Some((FLEX, [a, b, c, d, n0, n1, rest @ ..])) = parse(m) else { return None };
    let n = u16::from_le_bytes([*n0, *n1]) as usize;
    if rest.len() != 10 * n {
        return None;
    }
    let mut out = Vec::with_capacity(n);
    for ch in rest.chunks_exact(10) {
        let tip_h = f32::from_le_bytes([ch[0], ch[1], ch[2], ch[3]]);
        let tip_alpha = f32::from_le_bytes([ch[4], ch[5], ch[6], ch[7]]);
        if !tip_h.is_finite() || !tip_alpha.is_finite() {
            return None;
        }
        out.push(FlexSample { tip_h, tip_alpha, flutter: ch[8], strain: ch[9] });
    }
    Some((u32::from_le_bytes([*a, *b, *c, *d]), out))
}

/// Bounded chunking envelope for transports with a small per-packet cap (SWML v2's 896-byte limit).
pub mod chunk {
    use std::collections::HashMap;

    pub const HEADER_LEN: usize = 4;
    pub const MAX_CHUNKS: usize = 16;
    const TAG: u8 = 0xA5;
    const MAX_INFLIGHT: usize = 16;

    /// Split `payload` into packets each at most `max_packet` bytes. Returns empty if `payload`
    /// exceeds `MAX_CHUNKS` packets.
    pub fn encode(seq: u8, payload: &[u8], max_packet: usize) -> Vec<Vec<u8>> {
        let cap = max_packet.saturating_sub(HEADER_LEN);
        if cap == 0 {
            return Vec::new();
        }
        if payload.is_empty() {
            return vec![vec![TAG, seq, 0, 1]];
        }
        let total = payload.len().div_ceil(cap);
        if total > MAX_CHUNKS {
            return Vec::new();
        }
        payload
            .chunks(cap)
            .enumerate()
            .map(|(i, part)| {
                let mut pkt = Vec::with_capacity(HEADER_LEN + part.len());
                pkt.extend_from_slice(&[TAG, seq, i as u8, total as u8]);
                pkt.extend_from_slice(part);
                pkt
            })
            .collect()
    }

    struct Partial {
        total: usize,
        received: usize,
        parts: Vec<Option<Vec<u8>>>,
        stamp: u64,
    }

    /// Reassembles chunked messages per `(peer, seq)` with bounded memory.
    #[derive(Default)]
    pub struct Reassembler {
        inflight: HashMap<(u64, u8), Partial>,
        tick: u64,
    }

    impl Reassembler {
        pub fn push(&mut self, peer: u64, packet: &[u8]) -> Option<Vec<u8>> {
            let &[TAG, seq, idx, total, ref body @ ..] = packet else { return None };
            let (idx, total) = (idx as usize, total as usize);
            if total == 0 || total > MAX_CHUNKS || idx >= total {
                return None;
            }
            if total == 1 {
                return Some(body.to_vec());
            }
            self.tick = self.tick.wrapping_add(1);
            let stamp = self.tick;
            if self.inflight.len() >= MAX_INFLIGHT && !self.inflight.contains_key(&(peer, seq)) {
                if let Some(&oldest) = self.inflight.iter().min_by_key(|(_, p)| p.stamp).map(|(k, _)| k) {
                    self.inflight.remove(&oldest);
                }
            }
            let entry = self.inflight.entry((peer, seq)).or_insert_with(|| Partial {
                total,
                received: 0,
                parts: vec![None; total],
                stamp,
            });
            if entry.total != total {
                *entry = Partial { total, received: 0, parts: vec![None; total], stamp };
            }
            entry.stamp = stamp;
            if entry.parts[idx].is_none() {
                entry.received += 1;
            }
            entry.parts[idx] = Some(body.to_vec());
            if entry.received < entry.total {
                return None;
            }
            let done = self.inflight.remove(&(peer, seq))?;
            let len: usize = done.parts.iter().flatten().map(Vec::len).sum();
            let mut out = Vec::with_capacity(len);
            for part in done.parts.into_iter().flatten() {
                out.extend_from_slice(&part);
            }
            Some(out)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    /// Players by SteamID64, each with an inbox; `connected` lists the sessions.
    #[derive(Default)]
    struct Net {
        inbox: HashMap<u64, Vec<(u64, Vec<u8>)>>,
        connected: Vec<(u64, u64)>,
        blocked: Vec<(u64, u64)>,
    }

    struct Port<'a>(&'a mut Net, u64);

    impl Transport for Port<'_> {
        fn connected(&self, peer: u64) -> bool {
            self.0.connected.iter().any(|&(a, b)| (a, b) == (self.1, peer) || (b, a) == (self.1, peer))
        }

        fn send(&mut self, to: u64, data: &[u8]) -> bool {
            let ok = self.connected(to) && !self.0.blocked.contains(&(self.1, to));
            if ok {
                self.0.inbox.entry(to).or_default().push((self.1, data.to_vec()));
            }
            ok
        }
        fn receive(&mut self) -> Vec<(u64, Vec<u8>)> {
            self.0.inbox.remove(&self.1).unwrap_or_default()
        }
    }

    const HOST: u64 = 1;
    const A: u64 = 2;
    const B: u64 = 3;

    #[test]
    fn client_gets_the_state_and_its_changes() {
        let mut net = Net { connected: vec![(HOST, A)], ..Default::default() };
        let (mut h, mut c) = (HostSync::new(), HostSync::new());
        let s1 = b"hs:101011".to_vec();
        // Client hello -> host answers -> client has it.
        assert_eq!(c.poll(&mut Port(&mut net, A), Role::Client(HOST), 0, b"own", b"M").state, None);
        let p = h.poll(&mut Port(&mut net, HOST), Role::Host, 0, &s1, b"M");
        assert_eq!(p.new_clients, vec![A]);
        assert_eq!(c.poll(&mut Port(&mut net, A), Role::Client(HOST), 10, b"own", b"M").state, Some(s1.clone()));
        // Nothing new: nothing sent.
        h.poll(&mut Port(&mut net, HOST), Role::Host, 20, &s1, b"M");
        assert_eq!(c.poll(&mut Port(&mut net, A), Role::Client(HOST), 30, b"own", b"M").state, None);
        // A change reaches the client on the host's next poll.
        let s2 = b"hs:001011".to_vec();
        assert_eq!(h.poll(&mut Port(&mut net, HOST), Role::Host, 40, &s2, b"M").broadcast, 1);
        assert_eq!(c.poll(&mut Port(&mut net, A), Role::Client(HOST), 50, b"own", b"M").state, Some(s2));
    }

    #[test]
    fn backpressure_retries_only_the_pending_client_with_the_latest_settings() {
        let mut net = Net { connected: vec![(HOST, A), (HOST, B)], ..Default::default() };
        Port(&mut net, A).send(HOST, &frame(HELLO, b"M"));
        Port(&mut net, B).send(HOST, &frame(HELLO, b"M"));
        let mut h = HostSync::new();
        h.poll(&mut Port(&mut net, HOST), Role::Host, 0, b"old", b"");
        net.inbox.clear();
        net.blocked.push((HOST, A));
        assert_eq!(h.poll(&mut Port(&mut net, HOST), Role::Host, 50, b"first", b"").broadcast, 1);
        assert_eq!(h.clients_with(b'M'), vec![A, B]);
        assert_eq!(h.poll(&mut Port(&mut net, HOST), Role::Host, 100, b"latest", b"").broadcast, 1);
        net.blocked.clear();
        assert_eq!(h.poll(&mut Port(&mut net, HOST), Role::Host, 101, b"latest", b"").broadcast, 0);
        assert_eq!(h.poll(&mut Port(&mut net, HOST), Role::Host, 100 + STATE_RETRY_MS, b"latest", b"").broadcast, 1);
        assert_eq!(net.inbox[&A], vec![(HOST, frame(STATE, b"latest"))]);
        assert_eq!(net.inbox[&B], vec![(HOST, frame(STATE, b"first")), (HOST, frame(STATE, b"latest"))]);
    }

    #[test]
    fn reconnect_to_the_same_host_starts_a_new_handshake() {
        let mut net = Net { connected: vec![(HOST, A)], ..Default::default() };
        let mut c = HostSync::new();
        Port(&mut net, HOST).send(A, &frame(STATE, b"old"));
        assert!(c.poll(&mut Port(&mut net, A), Role::Client(HOST), 0, b"", b"M").hello);
        net.connected.clear();
        assert!(!c.poll(&mut Port(&mut net, A), Role::Client(HOST), 50, b"", b"M").hello);
        net.connected.push((HOST, A));
        assert!(c.poll(&mut Port(&mut net, A), Role::Client(HOST), 100, b"", b"M").hello);
    }

    #[test]
    fn hellos_slow_down_and_stop_without_a_session() {
        let mut net = Net { connected: vec![(HOST, A)], ..Default::default() };
        let mut c = HostSync::new();
        let mut sent = 0;
        for ms in (0..200_000).step_by(100) {
            c.poll(&mut Port(&mut net, A), Role::Client(HOST), ms, b"", b"M");
            sent += net.inbox.remove(&HOST).map_or(0, |v| v.len());
        }
        // A host without the plugin: 30 fast hellos, then one per 30 s.
        assert_eq!(sent, HELLO_FAST_TRIES as usize + 5);
        // No session with the host: nothing is sent.
        let mut net = Net::default();
        let mut c = HostSync::new();
        c.poll(&mut Port(&mut net, A), Role::Client(HOST), 0, b"", b"M");
        assert!(net.inbox.is_empty());
    }

    #[test]
    fn only_the_host_is_believed_and_departed_clients_are_dropped() {
        let mut net = Net { connected: vec![(HOST, A), (HOST, B), (A, B)], ..Default::default() };
        let (mut h, mut a, mut b) = (HostSync::new(), HostSync::new(), HostSync::new());
        // Another client pretending to be the host.
        Port(&mut net, B).send(A, &frame(STATE, b"fake"));
        let p = a.poll(&mut Port(&mut net, A), Role::Client(HOST), 0, b"", b"M");
        assert_eq!((p.state, p.ignored), (None, 1));
        b.poll(&mut Port(&mut net, B), Role::Client(HOST), 0, b"", b"M");
        assert_eq!(h.poll(&mut Port(&mut net, HOST), Role::Host, 0, b"x", b"M").new_clients, vec![A, B]);
        // B leaves while settings are unchanged; it no longer gets the extra streams either.
        net.connected.retain(|&(x, y)| x != B && y != B);
        assert_eq!(h.poll(&mut Port(&mut net, HOST), Role::Host, 10, b"x", b"M").broadcast, 0);
        assert_eq!(h.clients(), vec![A]);
        assert_eq!(h.poll(&mut Port(&mut net, HOST), Role::Host, 15, b"y", b"M").broadcast, 1);
        // Leaving host mode forgets the clients.
        h.poll(&mut Port(&mut net, HOST), Role::Off, 20, b"y", b"M");
        assert!(h.clients().is_empty());
    }

    #[test]
    fn capabilities_and_motion_frames() {
        let mut net = Net { connected: vec![(HOST, A), (HOST, B)], ..Default::default() };
        let (mut h, mut a, mut b) = (HostSync::new(), HostSync::new(), HostSync::new());
        a.poll(&mut Port(&mut net, A), Role::Client(HOST), 0, b"", b"M");
        b.poll(&mut Port(&mut net, B), Role::Client(HOST), 0, b"", b"");
        h.poll(&mut Port(&mut net, HOST), Role::Host, 0, b"x", b"");
        assert_eq!((h.clients_with(b'M'), h.clients().len()), (vec![A], 2));
        let bodies = [[1.0, -2.5, 3.0, 0.1, 0.0, -0.2], [f32::NAN; 6]];
        let m = motion_frame(7, &bodies);
        let (id, got) = parse_motion(&m).unwrap();
        assert_eq!((id, got.len(), got[0]), (7, 2, bodies[0]));
        assert!(got[1].iter().all(|x| x.is_nan()));
        assert_eq!(parse_motion(&m[..m.len() - 1]), None);
        assert_eq!(parse_motion(&frame(STATE, b"x")), None);
        assert_eq!(parse_motion(&motion_frame(1, &[])), Some((1, vec![])));
    }

    #[test]
    fn other_versions_and_junk_are_ignored() {
        let mut net = Net { connected: vec![(HOST, A)], ..Default::default() };
        let mut c = HostSync::new();
        for m in [&b"SW\x02\x02new"[..], b"", b"S", b"XX\x01\x02"] {
            Port(&mut net, HOST).send(A, m);
        }
        let p = c.poll(&mut Port(&mut net, A), Role::Client(HOST), 0, b"", b"M");
        assert_eq!((p.state, p.ignored), (None, 4));
    }

    #[test]
    fn gload_round_trip() {
        let g = [
            GState { char_id: 7, dark: 255, desat: 128, red: 0, control: 0, out: true },
            GState { char_id: 0x0102_0304, dark: 1, desat: 2, red: 3, control: 255, out: false },
        ];
        let m = gload_frame(&g);
        assert_eq!(parse_gload(&m).unwrap(), g);
        assert_eq!(parse_gload(&gload_frame(&[])).unwrap(), vec![]);
        assert!(parse_gload(&m[..m.len() - 1]).is_none());
        assert!(parse_gload(&motion_frame(1, &[])).is_none());
        assert!(parse_motion(&m).is_none());
    }

    #[test]
    fn flex_round_trip() {
        let f = [
            FlexSample { tip_h: 0.235, tip_alpha: -0.042, flutter: 120, strain: 85 },
            FlexSample { tip_h: -0.11, tip_alpha: 0.015, flutter: 0, strain: 12 },
        ];
        let m = flex_frame(42, &f);
        assert_eq!(parse_flex(&m).unwrap(), (42, f.to_vec()));
        assert_eq!(parse_flex(&flex_frame(7, &[])).unwrap(), (7, vec![]));
        assert!(parse_flex(&m[..m.len() - 1]).is_none());
        assert!(parse_flex(&motion_frame(42, &[])).is_none());
        assert!(parse_flex(&flex_frame(1, &[FlexSample { tip_h: f32::NAN, tip_alpha: 0.0, flutter: 0, strain: 0 }])).is_none());
    }

    #[test]
    fn chunk_encode_and_reassemble() {
        let mut r = chunk::Reassembler::default();
        // Single-chunk and empty messages round-trip immediately.
        let single = chunk::encode(1, b"hello", 896);
        assert_eq!(single.len(), 1);
        assert_eq!(r.push(10, &single[0]), Some(b"hello".to_vec()));
        let empty = chunk::encode(2, b"", 896);
        assert_eq!(r.push(10, &empty[0]), Some(Vec::new()));

        // Multi-chunk message reassembles even when delivered out of order.
        let big: Vec<u8> = (0..2500).map(|i| (i % 251) as u8).collect();
        let pkts = chunk::encode(7, &big, 896);
        assert_eq!(pkts.len(), 3);
        assert!(pkts.iter().all(|p| p.len() <= 896));
        assert_eq!(r.push(10, &pkts[2]), None);
        assert_eq!(r.push(10, &pkts[0]), None);
        assert_eq!(r.push(10, &pkts[1]), Some(big));

        // Oversized message rejected cleanly.
        assert!(chunk::encode(9, &vec![0u8; 20_000], 896).is_empty());
    }
}
