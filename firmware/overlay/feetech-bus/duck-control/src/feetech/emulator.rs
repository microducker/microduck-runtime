//! An emulated FeeTech bus behind [`serialport::SerialPort`], for tests.
//!
//! Always compiled, like [`crate::io::FakeIo`] and for the same reason: `robotd`'s own tests drive
//! a [`super::FeetechIo`] through it too. Nothing in a running daemon constructs one.
//!
//! The seam is the port, not the controller: [`super::FeetechIo`] runs on `rustypot`'s real
//! protocol-1 controller, so every byte it sends is framed by `rustypot` and every reply is parsed
//! by `rustypot`, exactly as on a robot. Only the wire and the devices on it are made up. An
//! in-memory port rather than a pseudo-terminal because it needs no OS support, runs the same on
//! every host, and lets a test put a fault on a named reply of a named transaction rather than
//! hoping a timing race lands.
//!
//! **The wire runs on a virtual clock.** Each byte takes [`BYTE_TIME`] (1 Mbps, 8N1); a reply
//! starts [`Bus::set_return_delay`] after the request's last byte; a read that finds nothing within
//! the port's timeout advances the clock by the timeout and fails as a real port would. `rustypot`'s
//! drain-and-sleep before each request (`flush_if_needed`: poll, read what is there, sleep 5 ms,
//! poll again) is recognised by its call pattern and charged 5 ms of virtual time per sleep, so a
//! test can read what a failed transaction costs the next one. Wall-clock time is not modelled:
//! `rustypot` still really sleeps.
//!
//! **Half duplex, no echo, by default.** The robot's board drives the bus through an
//! auto-direction transceiver, and the host is assumed not to receive its own bytes. That is an
//! assumption about the board, not something any document here states — [`Bus::set_echo`] turns
//! the echo on so a test can show what the backend does if the assumption is wrong.
//!
//! The devices follow FeeTech's SDK (`SCS.cpp`, `HLSCL.h`): READ, WRITE, PING, SYNC READ and SYNC
//! WRITE; replies `FF FF id len err data.. ~sum`; a register file of 256 bytes. Addresses below 40
//! are EEPROM (`HLSCL.h`'s `EPROM` sections) and a write there persists only while the lock at 55
//! is 0. The live value changes either way — whether a locked EEPROM write takes effect at once on
//! an HD-1910 is **not known**, and this models the answer the backend's `set_gain` hopes for.
//! The host transmitting while a device is still answering is a collision on a half-duplex wire:
//! the request is lost (counted in [`Stats::collisions`]), the reply bytes are left as they were.
//! In a sync read each device answers in its own turn in the requested order, and a silent
//! device's turn is simply missing: also an assumption about the firmware.

use std::collections::VecDeque;
use std::io;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

/// One byte at 1 Mbps, 8N1: ten bit times.
pub const BYTE_TIME: Duration = Duration::from_micros(10);

/// What `rustypot`'s `flush_if_needed` sleeps after each drain (`FLUSH_RETRY_DELAY_MS`).
pub const RUSTYPOT_DRAIN_SLEEP: Duration = Duration::from_millis(5);

const INST_PING: u8 = 0x01;
const INST_READ: u8 = 0x02;
const INST_WRITE: u8 = 0x03;
const INST_SYNC_READ: u8 = 0x82;
const INST_SYNC_WRITE: u8 = 0x83;
const BROADCAST: u8 = 0xFE;
const EEPROM_END: usize = 40;
const LOCK: usize = 55;
const TORQUE: usize = 40;

/// A device on the bus: a servo or the IMU node. Both are a register file that answers.
#[derive(Debug, Clone)]
pub struct Device {
    /// The live register file, what a READ answers.
    pub regs: [u8; 256],
    /// What survives a power cycle: EEPROM addresses written while unlocked.
    pub eeprom: [u8; 256],
    /// Answers nothing at all, to anything.
    pub silent: bool,
    /// The error byte of every reply (`SCS::u8Status`).
    pub reply_status: u8,
    /// Addresses that acknowledge a write and keep what they held.
    pub stuck: Vec<usize>,
    /// Until when it is still sending a reply. A device does one thing at a time: one that is
    /// answering late does not also answer the next request on time.
    busy_until: Duration,
    /// Silent, or busy, for the request being handled.
    deaf: bool,
}

impl Device {
    pub fn new() -> Self {
        let mut regs = [0u8; 256];
        regs[LOCK] = 1;
        Self {
            regs,
            eeprom: regs,
            silent: false,
            reply_status: 0,
            stuck: Vec::new(),
            busy_until: Duration::ZERO,
            deaf: false,
        }
    }

    pub fn word(&self, addr: usize) -> u16 {
        u16::from_le_bytes([self.regs[addr], self.regs[addr + 1]])
    }

    pub fn set_word(&mut self, addr: usize, value: u16) {
        self.regs[addr..addr + 2].copy_from_slice(&value.to_le_bytes());
    }
}

impl Default for Device {
    fn default() -> Self {
        Self::new()
    }
}

/// A fault on the replies of one transaction — see [`Bus::script`].
#[derive(Debug, Clone, PartialEq)]
pub enum Fault {
    /// This device does not answer this transaction.
    Silent(u8),
    /// These bytes appear on the wire just before this device's reply.
    Junk { before: u8, bytes: Vec<u8> },
    /// This device's reply has its checksum byte flipped.
    BadChecksum(u8),
    /// This device's reply arrives this much later than its turn.
    Late { id: u8, by: Duration },
    /// Every reply of the transaction arrives this much later.
    AllLate(Duration),
    /// These two answer in each other's turn.
    Swap(u8, u8),
    /// This device's reply is cut after this many bytes.
    Truncate { id: u8, keep: usize },
    /// This device's reply loses the byte at this index.
    DropByte { id: u8, at: usize },
}

/// A decoded instruction packet the host sent.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Instruction {
    pub id: u8,
    pub inst: u8,
    pub params: Vec<u8>,
}

/// One register write as a device saw it, with the state it was in.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RegWrite {
    pub id: u8,
    pub addr: u8,
    pub data: Vec<u8>,
    /// The EEPROM lock (address 55) at the moment of the write.
    pub locked: bool,
    /// Torque enable (address 40) at the moment of the write.
    pub torque: bool,
    /// Whether it came in a SYNC WRITE rather than a WRITE.
    pub sync: bool,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Reads that found nothing within the timeout.
    pub timeouts: u32,
    /// `rustypot` drain sleeps (5 ms each) charged to the clock.
    pub drain_sleeps: u32,
    /// Requests the host sent while a device was still talking. Half duplex: both are garbled,
    /// and the devices ignore the request.
    pub collisions: u32,
}

struct State {
    devices: Vec<(u8, Device)>,
    now: Duration,
    /// When the host's last transmitted byte leaves the wire.
    tx_free_at: Duration,
    timeout: Duration,
    return_delay: Duration,
    echo: bool,
    /// Bytes on their way to the host, with the time each arrives. Kept sorted by time.
    rx: VecDeque<(Duration, u8)>,
    tx_partial: Vec<u8>,
    scripted: VecDeque<Vec<Fault>>,
    instructions: Vec<Instruction>,
    writes: Vec<RegWrite>,
    stats: Stats,
    last_call_was_poll: bool,
    drain_sleep_pending: bool,
}

impl State {
    fn device(&mut self, id: u8) -> Option<&mut Device> {
        self.devices
            .iter_mut()
            .find(|(i, _)| *i == id)
            .map(|(_, d)| d)
    }

    fn deliver(&mut self, at: Duration, byte: u8) {
        let pos = self.rx.partition_point(|(t, _)| *t <= at);
        self.rx.insert(pos, (at, byte));
    }

    fn arrived(&self) -> usize {
        self.rx.iter().take_while(|(t, _)| *t <= self.now).count()
    }

    fn write_regs(&mut self, id: u8, addr: u8, data: &[u8], sync: bool) {
        let Some(dev) = self.device(id) else { return };
        let record = RegWrite {
            id,
            addr,
            data: data.to_vec(),
            locked: dev.regs[LOCK] != 0,
            torque: dev.regs[TORQUE] != 0,
            sync,
        };
        for (i, &b) in data.iter().enumerate() {
            let a = addr as usize + i;
            if a >= 256 {
                break;
            }
            if dev.stuck.contains(&a) {
                continue;
            }
            let unlocked = dev.regs[LOCK] == 0;
            dev.regs[a] = b;
            if a < EEPROM_END && unlocked {
                dev.eeprom[a] = b;
            }
        }
        self.writes.push(record);
    }

    /// One complete instruction packet from the host, whose last byte leaves the wire at `end`.
    fn handle(&mut self, packet: &[u8], end: Duration) {
        for (_, d) in self.devices.iter_mut() {
            d.deaf = d.silent || d.busy_until > end;
        }
        let id = packet[2];
        let inst = packet[4];
        let params = packet[5..packet.len() - 1].to_vec();
        let sum = packet[2..packet.len() - 1]
            .iter()
            .fold(0u8, |a, &b| a.wrapping_add(b));
        self.instructions.push(Instruction {
            id,
            inst,
            params: params.clone(),
        });
        if !sum != packet[packet.len() - 1] {
            return; // a device ignores a packet whose checksum fails
        }

        // (id, error byte, data) for each reply, in the order they answer.
        let mut replies: Vec<(u8, Vec<u8>)> = Vec::new();
        match inst {
            INST_SYNC_READ if id == BROADCAST && params.len() >= 2 => {
                let (addr, len) = (params[0] as usize, params[1] as usize);
                for &target in &params[2..] {
                    if let Some(dev) = self.device(target).filter(|d| !d.deaf) {
                        replies.push((target, read_block(dev, addr, len)));
                    }
                }
            }
            INST_SYNC_WRITE if id == BROADCAST && params.len() >= 2 => {
                let (addr, len) = (params[0], params[1] as usize);
                for chunk in params[2..].chunks(len + 1) {
                    if chunk.len() == len + 1 && !self.device(chunk[0]).is_none_or(|d| d.deaf) {
                        self.write_regs(chunk[0], addr, &chunk[1..], true);
                    }
                }
            }
            INST_READ if params.len() == 2 => {
                if let Some(dev) = self.device(id).filter(|d| !d.deaf) {
                    replies.push((id, read_block(dev, params[0] as usize, params[1] as usize)));
                }
            }
            INST_WRITE if !params.is_empty() => {
                if self.device(id).is_some_and(|d| !d.deaf) {
                    self.write_regs(id, params[0], &params[1..], false);
                    replies.push((id, Vec::new()));
                }
            }
            INST_PING if self.device(id).is_some_and(|d| !d.deaf) => {
                replies.push((id, Vec::new()));
            }
            // Anything else — a reset, a factory recovery, a Dynamixel REBOOT — is recorded and
            // left unanswered, so a test can assert it was never sent.
            _ => {}
        }
        if replies.is_empty() {
            return;
        }

        let faults = self.scripted.pop_front().unwrap_or_default();
        let mut frames: Vec<(u8, Vec<u8>, Duration)> = replies
            .into_iter()
            .map(|(rid, data)| {
                let status = self.device(rid).map_or(0, |d| d.reply_status);
                (rid, reply_frame(rid, status, &data), Duration::ZERO)
            })
            .collect();
        let mut junk: Vec<(usize, Vec<u8>)> = Vec::new();
        let mut all_late = Duration::ZERO;
        for fault in &faults {
            let at = |frames: &[(u8, Vec<u8>, Duration)], id: u8| {
                frames.iter().position(|(i, _, _)| *i == id)
            };
            match fault {
                Fault::Silent(i) => frames.retain(|(f, _, _)| f != i),
                Fault::BadChecksum(i) => {
                    if let Some(p) = at(&frames, *i) {
                        *frames[p].1.last_mut().expect("a frame has a checksum") ^= 0x55;
                    }
                }
                Fault::Late { id, by } => {
                    if let Some(p) = at(&frames, *id) {
                        frames[p].2 = *by;
                    }
                }
                Fault::AllLate(by) => all_late = *by,
                Fault::Swap(a, b) => {
                    if let (Some(pa), Some(pb)) = (at(&frames, *a), at(&frames, *b)) {
                        frames.swap(pa, pb);
                    }
                }
                Fault::Truncate { id, keep } => {
                    if let Some(p) = at(&frames, *id) {
                        frames[p].1.truncate(*keep);
                    }
                }
                Fault::DropByte { id, at: i } => {
                    if let Some(p) = at(&frames, *id)
                        && *i < frames[p].1.len()
                    {
                        frames[p].1.remove(*i);
                    }
                }
                Fault::Junk { before, bytes } => {
                    if let Some(p) = at(&frames, *before) {
                        junk.push((p, bytes.clone()));
                    }
                }
            }
        }

        // Lay the replies out on the wire one after another. A late one keeps its turn's start
        // time plus its delay and does not hold up the others: a device that answers late talks
        // whenever it talks, over whoever is on the wire then.
        let mut t = end + all_late;
        for (index, (id, bytes, late)) in frames.iter().enumerate() {
            for (_, j) in junk.iter().filter(|(p, _)| *p == index) {
                for &b in j {
                    t += BYTE_TIME;
                    self.deliver(t, b);
                }
            }
            t += self.return_delay;
            let mut ft = t + *late;
            for &b in bytes {
                ft += BYTE_TIME;
                self.deliver(ft, b);
            }
            if let Some(dev) = self.device(*id) {
                dev.busy_until = ft;
            }
            if late.is_zero() {
                t = ft;
            }
        }
    }
}

fn read_block(dev: &Device, addr: usize, len: usize) -> Vec<u8> {
    (addr..addr + len)
        .map(|a| dev.regs.get(a).copied().unwrap_or(0))
        .collect()
}

/// `FF FF id len err data.. ~sum`, as `SCS::Read` parses it.
pub fn reply_frame(id: u8, status: u8, data: &[u8]) -> Vec<u8> {
    let mut f = vec![0xFF, 0xFF, id, data.len() as u8 + 2, status];
    f.extend_from_slice(data);
    let sum = f[2..].iter().fold(0u8, |a, &b| a.wrapping_add(b));
    f.push(!sum);
    f
}

/// The bus, and the handle a test keeps to it after giving the port away.
#[derive(Clone)]
pub struct Bus(Arc<Mutex<State>>);

impl Bus {
    pub fn new() -> Self {
        Self(Arc::new(Mutex::new(State {
            devices: Vec::new(),
            now: Duration::ZERO,
            tx_free_at: Duration::ZERO,
            timeout: Duration::from_millis(30),
            return_delay: Duration::ZERO,
            echo: false,
            rx: VecDeque::new(),
            tx_partial: Vec::new(),
            scripted: VecDeque::new(),
            instructions: Vec::new(),
            writes: Vec::new(),
            stats: Stats::default(),
            last_call_was_poll: false,
            drain_sleep_pending: false,
        })))
    }

    fn state(&self) -> MutexGuard<'_, State> {
        self.0.lock().expect("emulated bus poisoned")
    }

    pub fn add(&self, id: u8, device: Device) {
        self.state().devices.push((id, device));
    }

    /// A port onto this bus, for [`super::FeetechIo::with_port`] or `rustypot` directly.
    pub fn port(&self) -> Box<dyn serialport::SerialPort> {
        Box::new(Port(self.clone()))
    }

    pub fn device<R>(&self, id: u8, f: impl FnOnce(&mut Device) -> R) -> R {
        f(self.state().device(id).expect("no such device"))
    }

    /// Faults for the next transaction that draws a reply; each call queues one transaction's.
    pub fn script(&self, faults: Vec<Fault>) {
        self.state().scripted.push_back(faults);
    }

    pub fn set_echo(&self, on: bool) {
        self.state().echo = on;
    }

    pub fn set_return_delay(&self, delay: Duration) {
        self.state().return_delay = delay;
    }

    pub fn now(&self) -> Duration {
        self.state().now
    }

    /// Let time pass with the host doing nothing, as between two ticks.
    pub fn advance_to(&self, t: Duration) {
        let mut s = self.state();
        s.now = s.now.max(t);
        s.last_call_was_poll = false;
        s.drain_sleep_pending = false;
    }

    pub fn stats(&self) -> Stats {
        self.state().stats
    }

    pub fn instructions(&self) -> Vec<Instruction> {
        self.state().instructions.clone()
    }

    pub fn writes(&self) -> Vec<RegWrite> {
        self.state().writes.clone()
    }

    pub fn clear_log(&self) {
        let mut s = self.state();
        s.instructions.clear();
        s.writes.clear();
    }

    /// Bytes still on their way or waiting, arrived or not.
    pub fn in_flight(&self) -> usize {
        self.state().rx.len()
    }
}

impl Default for Bus {
    fn default() -> Self {
        Self::new()
    }
}

struct Port(Bus);

impl io::Read for Port {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let mut s = self.0.state();
        // `rustypot`'s drain is the only caller that polls and then reads: remember it, so the
        // poll after its sleep is charged the sleep.
        if s.last_call_was_poll {
            s.drain_sleep_pending = true;
        }
        s.last_call_was_poll = false;
        let deadline = s.now + s.timeout;
        match s.rx.front() {
            Some(&(t, _)) if t <= deadline => s.now = s.now.max(t),
            _ => {
                s.now = deadline;
                s.stats.timeouts += 1;
                return Err(io::Error::new(io::ErrorKind::TimedOut, "emulated timeout"));
            }
        }
        let mut n = 0;
        while n < buf.len() {
            match s.rx.front() {
                Some(&(t, b)) if t <= s.now => {
                    buf[n] = b;
                    s.rx.pop_front();
                    n += 1;
                }
                _ => break,
            }
        }
        Ok(n)
    }
}

impl io::Write for Port {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let mut s = self.0.state();
        s.last_call_was_poll = false;
        s.drain_sleep_pending = false;
        let start = s.now.max(s.tx_free_at);
        let mut t = start;
        let end = start + BYTE_TIME * buf.len() as u32;
        let collided =
            s.rx.iter()
                .any(|(at, _)| *at > start && *at <= end + BYTE_TIME);
        for &b in buf {
            t += BYTE_TIME;
            if s.echo {
                s.deliver(t, b);
            }
        }
        s.tx_free_at = t;
        s.tx_partial.extend_from_slice(buf);
        loop {
            // Resynchronise on a header; the host never sends anything else, so this only
            // matters if a test writes garbage on purpose.
            while s.tx_partial.len() >= 2 && s.tx_partial[..2] != [0xFF, 0xFF] {
                s.tx_partial.remove(0);
            }
            if s.tx_partial.len() < 4 {
                break;
            }
            let total = 4 + s.tx_partial[3] as usize;
            if s.tx_partial.len() < total {
                break;
            }
            let packet: Vec<u8> = s.tx_partial.drain(..total).collect();
            if collided {
                s.stats.collisions += 1;
                s.instructions.push(Instruction {
                    id: packet[2],
                    inst: packet[4],
                    params: packet[5..packet.len() - 1].to_vec(),
                });
                continue;
            }
            s.handle(&packet, t);
        }
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl serialport::SerialPort for Port {
    fn name(&self) -> Option<String> {
        Some("emulated".to_owned())
    }
    fn baud_rate(&self) -> serialport::Result<u32> {
        Ok(super::BAUD_RATE)
    }
    fn data_bits(&self) -> serialport::Result<serialport::DataBits> {
        Ok(serialport::DataBits::Eight)
    }
    fn flow_control(&self) -> serialport::Result<serialport::FlowControl> {
        Ok(serialport::FlowControl::None)
    }
    fn parity(&self) -> serialport::Result<serialport::Parity> {
        Ok(serialport::Parity::None)
    }
    fn stop_bits(&self) -> serialport::Result<serialport::StopBits> {
        Ok(serialport::StopBits::One)
    }
    fn timeout(&self) -> Duration {
        self.0.state().timeout
    }
    fn set_baud_rate(&mut self, _: u32) -> serialport::Result<()> {
        Ok(())
    }
    fn set_data_bits(&mut self, _: serialport::DataBits) -> serialport::Result<()> {
        Ok(())
    }
    fn set_flow_control(&mut self, _: serialport::FlowControl) -> serialport::Result<()> {
        Ok(())
    }
    fn set_parity(&mut self, _: serialport::Parity) -> serialport::Result<()> {
        Ok(())
    }
    fn set_stop_bits(&mut self, _: serialport::StopBits) -> serialport::Result<()> {
        Ok(())
    }
    fn set_timeout(&mut self, timeout: Duration) -> serialport::Result<()> {
        self.0.state().timeout = timeout;
        Ok(())
    }
    fn write_request_to_send(&mut self, _: bool) -> serialport::Result<()> {
        Ok(())
    }
    fn write_data_terminal_ready(&mut self, _: bool) -> serialport::Result<()> {
        Ok(())
    }
    fn read_clear_to_send(&mut self) -> serialport::Result<bool> {
        Ok(true)
    }
    fn read_data_set_ready(&mut self) -> serialport::Result<bool> {
        Ok(true)
    }
    fn read_ring_indicator(&mut self) -> serialport::Result<bool> {
        Ok(false)
    }
    fn read_carrier_detect(&mut self) -> serialport::Result<bool> {
        Ok(true)
    }
    fn bytes_to_read(&self) -> serialport::Result<u32> {
        let mut s = self.0.state();
        if s.drain_sleep_pending {
            s.drain_sleep_pending = false;
            s.now += RUSTYPOT_DRAIN_SLEEP;
            s.stats.drain_sleeps += 1;
        }
        s.last_call_was_poll = true;
        Ok(s.arrived() as u32)
    }
    fn bytes_to_write(&self) -> serialport::Result<u32> {
        Ok(0)
    }
    fn clear(&self, buffer: serialport::ClearBuffer) -> serialport::Result<()> {
        let mut s = self.0.state();
        if !matches!(buffer, serialport::ClearBuffer::Output) {
            let n = s.arrived();
            s.rx.drain(..n);
        }
        Ok(())
    }
    fn try_clone(&self) -> serialport::Result<Box<dyn serialport::SerialPort>> {
        Ok(Box::new(Port(self.0.clone())))
    }
    fn set_break(&self) -> serialport::Result<()> {
        Ok(())
    }
    fn clear_break(&self) -> serialport::Result<()> {
        Ok(())
    }
}
