//! ESP32 UART: 115200 8N1, RX p22 (FlexIO3_D8), TX p20 (FlexIO3_D10).
//!
//! The harness connects ESP32 header TX (GPIO17) -> p22, p20 -> header RX (GPIO16).
//! FlexIO samples and transmits in hardware. IRQs service bounded queues while
//! navigation runs; command decoding stays in main. Lost RX invalidates its frame.

#[derive(Clone, Copy, Debug, Default)]
pub struct RxDiagnostics {
    pub received_bytes: u32,
    pub hardware_errors: u32,
    pub buffer_overflows: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxEvent {
    Byte(u8),
    /// Reset the command parser before consuming any more bytes.
    Gap,
}

pub const RX_BUFFER_BYTES: usize = 1024;
pub const TX_BUFFER_BYTES: usize = 512;
const FLEXIO_CLOCK_HZ: u32 = 30_000_000;

// Dual 8-bit baud counter: baud = clock / (2 * (TIMCMP[7:0] + 1)).
const fn baud_compare(clock_hz: u32, baud: u32) -> Option<u16> {
    if baud == 0 {
        return None;
    }
    let divider = (clock_hz as u64 + baud as u64) / (2 * baud as u64);
    if divider < 1 || divider > 256 {
        return None;
    }
    let actual_baud = clock_hz as u64 / (2 * divider);
    // Reject configurations outside 1% rather than silently clamping the baud.
    if actual_baud.abs_diff(baud as u64) * 100 > baud as u64 {
        return None;
    }
    // Eight data bits, two timer edges per bit; start/stop are configured below.
    Some((15 << 8) | (divider as u16 - 1))
}

struct RxBuffer<const N: usize> {
    bytes: [u8; N],
    head: usize,
    len: usize,
    gap_pending: bool,
    discard_until_zero: bool,
    diagnostics: RxDiagnostics,
}

impl<const N: usize> RxBuffer<N> {
    const fn new() -> Self {
        assert!(N > 0);
        Self {
            bytes: [0; N],
            head: 0,
            len: 0,
            gap_pending: false,
            discard_until_zero: false,
            diagnostics: RxDiagnostics {
                received_bytes: 0,
                hardware_errors: 0,
                buffer_overflows: 0,
            },
        }
    }

    fn invalidate(&mut self) {
        self.head = 0;
        self.len = 0;
        self.gap_pending = true;
        self.discard_until_zero = true;
    }

    fn hardware_error(&mut self) {
        self.diagnostics.hardware_errors = self.diagnostics.hardware_errors.wrapping_add(1);
        self.invalidate();
    }

    fn push(&mut self, byte: u8) {
        self.diagnostics.received_bytes = self.diagnostics.received_bytes.wrapping_add(1);
        if self.len == N {
            self.diagnostics.buffer_overflows = self.diagnostics.buffer_overflows.wrapping_add(1);
            self.invalidate();
        }
        if self.discard_until_zero {
            // Never treat a newline in a damaged binary packet as a boundary.
            // Ground heartbeats also supply this zero when commands are idle.
            self.discard_until_zero = byte != 0;
            return;
        }
        self.bytes[(self.head + self.len) % N] = byte;
        self.len += 1;
    }

    fn pop(&mut self) -> Option<RxEvent> {
        if self.gap_pending {
            self.gap_pending = false;
            return Some(RxEvent::Gap);
        }
        if self.len == 0 {
            return None;
        }
        let byte = self.bytes[self.head];
        self.head = (self.head + 1) % N;
        self.len -= 1;
        Some(RxEvent::Byte(byte))
    }
}

/// Backpressure preserves every accepted byte; full queues never overwrite data.
struct TxBuffer<const N: usize> {
    bytes: [u8; N],
    head: usize,
    len: usize,
}

impl<const N: usize> TxBuffer<N> {
    const fn new() -> Self {
        assert!(N > 0);
        Self {
            bytes: [0; N],
            head: 0,
            len: 0,
        }
    }

    fn push(&mut self, byte: u8) -> bool {
        if self.len == N {
            return false;
        }
        self.bytes[(self.head + self.len) % N] = byte;
        self.len += 1;
        true
    }

    fn pop(&mut self) -> Option<u8> {
        if self.len == 0 {
            return None;
        }
        let byte = self.bytes[self.head];
        self.head = (self.head + 1) % N;
        self.len -= 1;
        Some(byte)
    }
}

#[cfg(target_arch = "arm")]
pub use hardware::Esp32Uart;

#[cfg(target_arch = "arm")]
mod hardware {
    use super::*;
    use ral::flexio::{CTRL, SHIFTCFG, SHIFTCTL, TIMCFG, TIMCTL};
    use teensy4_bsp::{
        hal::{ccm, iomuxc},
        pins::common::{P20, P22},
        ral,
    };

    const RX_SHIFTER: usize = 0;
    const TX_SHIFTER: usize = 1;
    const RX_MASK: u32 = 1 << RX_SHIFTER;
    const TX_MASK: u32 = 1 << TX_SHIFTER;

    /// Owns FlexIO3 and p20/p22. FlexIO2 shares its clock and is also reserved.
    pub struct Esp32Uart {
        regs: ral::flexio::FLEXIO3,
        _shared_clock: ral::flexio::FLEXIO2,
        _rx: P22,
        _tx: P20,
        buffer: RxBuffer<RX_BUFFER_BYTES>,
        tx_buffer: TxBuffer<TX_BUFFER_BYTES>,
        tx_loaded: u32,
        discard_next: bool,
    }

    impl Esp32Uart {
        pub fn new(
            regs: ral::flexio::FLEXIO3,
            flexio2: ral::flexio::FLEXIO2,
            mut rx: P22,
            mut tx: P20,
            ccm: &mut ral::ccm::CCM,
            baud: u32,
        ) -> Self {
            let compare = baud_compare(FLEXIO_CLOCK_HZ, baud).expect("unsupported ESP32 baud");
            // BSP starts PLL3 at 480 MHz. FlexIO2/3 share this root; neither is
            // otherwise used by the flight binary. No sensor/PWM clocks change.
            ccm::clock_gate::flexio::<2>().set(ccm, ccm::clock_gate::OFF);
            ccm::clock_gate::flexio::<3>().set(ccm, ccm::clock_gate::OFF);
            ccm::flexio2_clk::set_selection(ccm, ccm::flexio2_clk::Selection::Pll3SwClk);
            ccm::flexio2_clk::set_predivider(ccm, 4);
            ccm::flexio2_clk::set_divider(ccm, 4);
            ccm::clock_gate::flexio::<3>().set(ccm, ccm::clock_gate::ON);

            iomuxc::flexio::prepare::<3, _>(&mut rx);
            iomuxc::configure(
                &mut rx,
                iomuxc::Config::zero()
                    .set_pull_keeper(Some(iomuxc::PullKeeper::Pullup100k))
                    .set_hysteresis(iomuxc::Hysteresis::Enabled),
            );
            let rx_pin = <P22 as iomuxc::flexio::Pin<3>>::OFFSET as u32;
            let tx_pin = <P20 as iomuxc::flexio::Pin<3>>::OFFSET as u32;
            // An output needs a nonzero drive strength; Config::zero() alone
            // would disable the pad driver even with the TX shifter enabled.
            iomuxc::configure(
                &mut tx,
                iomuxc::Config::zero()
                    .set_pull_keeper(Some(iomuxc::PullKeeper::Pullup100k))
                    .set_drive_strength(iomuxc::DriveStrength::R0_6)
                    .set_speed(iomuxc::Speed::Low)
                    .set_slew_rate(iomuxc::SlewRate::Slow),
            );

            regs.CTRL.write(CTRL::SWRST::mask);
            regs.CTRL.write(0);
            // NXP i.MX RT1060 RM, FlexIO UART examples (section 50.4.2):
            // https://www.pjrc.com/teensy/IMXRT1060RM_rev3.pdf
            // Shifter 0, timer 0, noninverted data, start=0, stop=1, LSB first.
            regs.SHIFTCFG[0]
                .write((2 << SHIFTCFG::SSTART::offset) | (3 << SHIFTCFG::SSTOP::offset));
            regs.SHIFTCTL[0].write(
                (1 << SHIFTCTL::SMOD::offset)
                    | (rx_pin << SHIFTCTL::PINSEL::offset)
                    | SHIFTCTL::TIMPOL::mask,
            );
            regs.TIMCMP[0].write(compare as u32);
            // Start/restart on falling RX edge (inverted timer pin), sample on
            // falling timer edges, stop after eight bits and check the stop bit.
            regs.TIMCFG[0].write(
                TIMCFG::TSTART::mask
                    | (2 << TIMCFG::TSTOP::offset)
                    | (4 << TIMCFG::TIMENA::offset)
                    | (2 << TIMCFG::TIMDIS::offset)
                    | (4 << TIMCFG::TIMRST::offset)
                    | (2 << TIMCFG::TIMOUT::offset),
            );
            regs.TIMCTL[0].write(
                (1 << TIMCTL::TIMOD::offset)
                    | TIMCTL::PINPOL::mask
                    | (rx_pin << TIMCTL::PINSEL::offset),
            );

            // TX shifter 1 / timer 1: noninverted output, start=0, stop=1.
            // Timer trigger 4*n+1 selects shifter n's status, inverted so that
            // a populated transmit buffer starts the baud counter.
            regs.SHIFTCFG[TX_SHIFTER]
                .write((2 << SHIFTCFG::SSTART::offset) | (3 << SHIFTCFG::SSTOP::offset));
            regs.SHIFTCTL[TX_SHIFTER].write(
                (2 << SHIFTCTL::SMOD::offset)
                    | (3 << SHIFTCTL::PINCFG::offset)
                    | (tx_pin << SHIFTCTL::PINSEL::offset)
                    | (1 << SHIFTCTL::TIMSEL::offset),
            );
            regs.TIMCMP[1].write(compare as u32);
            regs.TIMCFG[1].write(
                TIMCFG::TSTART::mask
                    | (2 << TIMCFG::TSTOP::offset)
                    | (2 << TIMCFG::TIMENA::offset)
                    | (2 << TIMCFG::TIMDIS::offset),
            );
            regs.TIMCTL[1].write(
                (1 << TIMCTL::TIMOD::offset)
                    | (tx_pin << TIMCTL::PINSEL::offset)
                    | TIMCTL::TRGSRC::mask
                    | TIMCTL::TRGPOL::mask
                    | (((4 * TX_SHIFTER + 1) as u32) << TIMCTL::TRGSEL::offset),
            );
            // Keep TX's empty-buffer status intact; clearing it would strand
            // the first byte. TX interrupts are armed only after enqueueing.
            regs.SHIFTSTAT.write(RX_MASK);
            regs.SHIFTERR.write(RX_MASK | TX_MASK);
            regs.TIMSTAT.write(3);
            regs.SHIFTSIEN.write(RX_MASK);
            regs.SHIFTEIEN.write(RX_MASK);
            regs.CTRL.write(CTRL::FLEXEN::mask);
            iomuxc::flexio::prepare::<3, _>(&mut tx);

            Self {
                regs,
                _shared_clock: flexio2,
                _rx: rx,
                _tx: tx,
                buffer: RxBuffer::new(),
                tx_buffer: TxBuffer::new(),
                tx_loaded: 0,
                discard_next: false,
            }
        }

        /// Bounded service: no parsing, floating point, logging, or waiting here.
        pub fn service_interrupt(&mut self) {
            for _ in 0..8 {
                let active = self.regs.SHIFTSTAT.read() & self.regs.SHIFTSIEN.read();
                let ready = active & RX_MASK != 0;
                let error = self.regs.SHIFTERR.read() & RX_MASK != 0;
                if active == 0 && !error {
                    break;
                }
                if error {
                    self.buffer.hardware_error();
                    self.discard_next = true;
                    self.regs.SHIFTERR.write(RX_MASK);
                }
                if ready {
                    // Byte-swapped alias places the received byte in bits 7:0.
                    // Reading clears SHIFTSTAT; no write-to-clear race on data.
                    let byte = self.regs.SHIFTBUFBYS[RX_SHIFTER].read() as u8;
                    if self.discard_next {
                        self.buffer.diagnostics.received_bytes =
                            self.buffer.diagnostics.received_bytes.wrapping_add(1);
                        self.discard_next = false;
                    } else {
                        self.buffer.push(byte);
                    }
                }
                if active & TX_MASK != 0 {
                    if let Some(byte) = self.tx_buffer.pop() {
                        // Normal SHIFTBUF access sends the low byte LSB first.
                        self.regs.SHIFTERR.write(TX_MASK);
                        self.regs.SHIFTBUF[TX_SHIFTER].write(byte as u32);
                        self.tx_loaded = self.tx_loaded.wrapping_add(1);
                    }
                    if self.tx_buffer.len == 0 {
                        // The final character/stop bit finishes in hardware.
                        // Masking prevents an empty-queue interrupt storm.
                        self.regs
                            .SHIFTSIEN
                            .write(self.regs.SHIFTSIEN.read() & !TX_MASK);
                    }
                }
            }
        }

        pub fn pop(&mut self) -> Option<RxEvent> {
            self.buffer.pop()
        }
        pub fn diagnostics(&self) -> RxDiagnostics {
            self.buffer.diagnostics
        }
        pub fn pin_high(&self) -> bool {
            self.regs.PIN.read() & (1 << <P22 as iomuxc::flexio::Pin<3>>::OFFSET) != 0
        }
        /// Queue one byte without waiting. Main and IRQ access are serialized
        /// by the caller's short critical sections.
        pub fn try_write(&mut self, byte: u8) -> bool {
            if !self.tx_buffer.push(byte) {
                return false;
            }
            self.regs
                .SHIFTSIEN
                .write(self.regs.SHIFTSIEN.read() | TX_MASK);
            true
        }
        pub fn tx_loaded(&self) -> u32 {
            self.tx_loaded
        }
        pub fn tx_pending(&self) -> usize {
            self.tx_buffer.len
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::link::{CommandParser, LinkCommand, TextCommand};

    #[test]
    fn full_tx_queue_retries_without_overwriting_or_reordering() {
        let mut buffer = TxBuffer::<4>::new();
        for byte in 0..4 {
            assert!(buffer.push(byte));
        }
        assert!(!buffer.push(4));
        assert_eq!(buffer.pop(), Some(0));
        assert!(buffer.push(4));
        assert!(!buffer.push(5));
        for byte in 1..=4 {
            assert_eq!(buffer.pop(), Some(byte));
        }
        assert_eq!(buffer.pop(), None);
        assert!(buffer.push(5));
        assert_eq!(buffer.pop(), Some(5));
    }

    #[test]
    fn tx_backpressure_preserves_a_continuous_stream_across_wraps() {
        let mut buffer = TxBuffer::<TX_BUFFER_BYTES>::new();
        let mut queued = 0_usize;
        let mut loaded = 0_usize;
        while loaded < 5000 {
            // Producer runs in bursts, consumer represents hardware IRQs.
            while queued < 5000 && buffer.push((queued % 251) as u8) {
                queued += 1;
            }
            for _ in 0..17 {
                if let Some(byte) = buffer.pop() {
                    assert_eq!(byte, (loaded % 251) as u8);
                    loaded += 1;
                }
            }
        }
        assert_eq!(queued, loaded);
        assert_eq!(buffer.pop(), None);
    }

    fn drain<const N: usize>(
        buffer: &mut RxBuffer<N>,
        parser: &mut CommandParser<256>,
    ) -> Option<LinkCommand> {
        let mut command = None;
        while let Some(event) = buffer.pop() {
            match event {
                RxEvent::Gap => parser.reset(),
                RxEvent::Byte(byte) => {
                    if let Some(decoded) = parser.ingest(byte) {
                        command = Some(decoded);
                    }
                }
            }
        }
        command
    }

    fn push_ready_frame<const N: usize>(buffer: &mut RxBuffer<N>) {
        let mut frame = [0u8; 16];
        let len = crate::link::encode_uplink(&TextCommand::Ready, &mut frame).unwrap();
        for &byte in &frame[..len] {
            buffer.push(byte);
        }
    }

    #[test]
    fn baud_matches_115200_and_rejects_unrepresentable_rates() {
        let compare = baud_compare(FLEXIO_CLOCK_HZ, 115_200).unwrap();
        let actual = FLEXIO_CLOCK_HZ / (2 * ((compare as u32 & 255) + 1));
        assert!(actual.abs_diff(115_200) < 200);
        assert_eq!(baud_compare(FLEXIO_CLOCK_HZ, 0), None);
        assert_eq!(baud_compare(FLEXIO_CLOCK_HZ, 9_600), None);
        assert_eq!(baud_compare(FLEXIO_CLOCK_HZ, 20_000_000), None);
    }

    #[test]
    fn queue_wraps_without_reordering_bytes() {
        let mut buffer = RxBuffer::<7>::new();
        for round in 0..100_u8 {
            for byte in 0..5 {
                buffer.push(round.wrapping_add(byte));
            }
            for byte in 0..5 {
                assert_eq!(buffer.pop(), Some(RxEvent::Byte(round.wrapping_add(byte))));
            }
            assert_eq!(buffer.pop(), None);
        }
        assert_eq!(buffer.diagnostics.received_bytes, 500);
        assert_eq!(buffer.diagnostics.buffer_overflows, 0);
    }

    #[test]
    fn errors_reset_partial_commands_and_resynchronize_only_on_zero() {
        let mut buffer = RxBuffer::<32>::new();
        let mut parser = CommandParser::new();
        for &byte in b"ar" {
            buffer.push(byte);
        }
        assert!(drain(&mut buffer, &mut parser).is_none());
        buffer.hardware_error();
        for &byte in b"m\narm\n" {
            buffer.push(byte);
        }
        assert!(drain(&mut buffer, &mut parser).is_none());
        buffer.push(0);
        push_ready_frame(&mut buffer);
        assert!(matches!(
            drain(&mut buffer, &mut parser),
            Some(LinkCommand::Text(TextCommand::Ready))
        ));
        assert_eq!(buffer.diagnostics.hardware_errors, 1);
    }

    #[test]
    fn overflow_discards_queued_commands_and_recovers_at_delimiter() {
        let mut buffer = RxBuffer::<8>::new();
        let mut parser = CommandParser::new();
        for &byte in b"arm\0xxxxxarm\n" {
            buffer.push(byte);
        }
        assert!(drain(&mut buffer, &mut parser).is_none());
        buffer.push(0);
        push_ready_frame(&mut buffer);
        assert!(matches!(
            drain(&mut buffer, &mut parser),
            Some(LinkCommand::Text(TextCommand::Ready))
        ));
        assert_eq!(buffer.diagnostics.buffer_overflows, 1);
    }

    #[test]
    fn receives_complete_mpc_horizons_across_buffer_wraps() {
        let mut buffer = RxBuffer::<RX_BUFFER_BYTES>::new();
        let mut parser = CommandParser::new();
        for seq_id in 0..30 {
            let command = monoprop_common::LegacyGroundCommand {
                seq_id,
                thrust_seq: [0.4; monoprop_common::MPC_HORIZON_STEPS],
                gimbal_theta_seq: [0.03; monoprop_common::MPC_HORIZON_STEPS],
                gimbal_phi_seq: [-0.02; monoprop_common::MPC_HORIZON_STEPS],
            };
            let mut packet = [0; 256];
            let len = crate::link::encode_uplink(&command, &mut packet).unwrap();
            for &byte in packet[..len].iter() {
                buffer.push(byte);
            }
            match drain(&mut buffer, &mut parser).unwrap() {
                LinkCommand::LegacyControl(received) => {
                    assert_eq!(received.seq_id, seq_id);
                    assert_eq!(received.thrust_seq, command.thrust_seq);
                    assert_eq!(received.gimbal_theta_seq, command.gimbal_theta_seq);
                    assert_eq!(received.gimbal_phi_seq, command.gimbal_phi_seq);
                }
                _ => panic!("wrong decoded command"),
            }
        }
        assert_eq!(buffer.diagnostics.buffer_overflows, 0);
    }
}
