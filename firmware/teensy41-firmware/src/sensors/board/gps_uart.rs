//! Hardware UART for GPS: GPS TX -> Teensy p28 (RX7), GPS RX <- Teensy p29 (TX7).
//!
//! Uses the dedicated on-chip LPUART7 peripheral with hardware FIFOs and interrupts.

use teensy4_bsp::{board, hal::lpuart, pins, ral};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GpsUartRxError {
    Overrun,
    ReceiveFlags(u32),
}

#[derive(Clone, Copy, Debug)]
pub struct GpsUartDiagnostics {
    pub is_receive_active: bool,
    pub is_transmit_empty: bool,
    pub raw_status: u32,
    pub raw_fifo: u32,
    pub overrun_errors: u32,
    pub data_errors: u32,
    pub last_error_status: u32,
    pub last_data_error_flags: u32,
}

pub struct MonopropGpsUart {
    uart: board::Lpuart7,
    baud: u32,
    overrun_errors: u32,
    data_errors: u32,
    last_error_status: u32,
    last_data_error_flags: u32,
}

/// imxrt-hal 0.5.14 merges STAT | (FIFO >> 4) without masking FIFO.
/// FIFO.TXEMPT (bit 23) then aliases STAT.OR (bit 19), and RXEMPT aliases NF.
/// Only FIFO's documented error flags belong in the HAL's combined Status.
fn decode_status(stat: u32, fifo: u32) -> lpuart::Status {
    let fifo_errors = fifo & (ral::lpuart::FIFO::RXUF::mask | ral::lpuart::FIFO::TXOF::mask);
    lpuart::Status::from_bits_truncate(stat | (fifo_errors >> 4))
}

impl MonopropGpsUart {
    pub(super) fn new(
        lpuart7: ral::lpuart::LPUART7,
        tx: pins::common::P29,
        rx: pins::common::P28,
        baud: u32,
    ) -> Self {
        let mut uart = board::lpuart(lpuart7, tx, rx, baud);
        uart.disable(|u| {
            // Interrupt on every RX byte, including the final checksum byte.
            // HAL's nonzero RX FIFO watermark can strand that last byte.
            u.disable_fifo(lpuart::Direction::Rx);
            u.enable_fifo(lpuart::Watermark::tx(0));
            u.set_interrupts(lpuart::Interrupts::empty());
        });
        Self {
            uart,
            baud,
            overrun_errors: 0,
            data_errors: 0,
            last_error_status: 0,
            last_data_error_flags: 0,
        }
    }

    pub fn actual_baud(&self) -> u32 {
        self.baud
    }

    fn registers(&self) -> (u32, u32) {
        // SAFETY: this driver owns LPUART7 through self.uart. These read-only
        // accesses borrow that same peripheral; no second owner is fabricated.
        // Callers serialize access to the driver (main's mutex or RTIC lock).
        unsafe {
            let regs = &*ral::lpuart::LPUART7;
            (
                ral::read_reg!(ral::lpuart, regs, STAT),
                ral::read_reg!(ral::lpuart, regs, FIFO),
            )
        }
    }

    pub fn diagnostics(&self) -> GpsUartDiagnostics {
        let (stat, fifo) = self.registers();
        let status = decode_status(stat, fifo);
        GpsUartDiagnostics {
            is_receive_active: status.contains(lpuart::Status::RECEIVE_ACTIVE),
            is_transmit_empty: status.contains(lpuart::Status::TRANSMIT_EMPTY),
            raw_status: stat,
            raw_fifo: fifo,
            overrun_errors: self.overrun_errors,
            data_errors: self.data_errors,
            last_error_status: self.last_error_status,
            last_data_error_flags: self.last_data_error_flags,
        }
    }

    pub fn enable_receive_interrupt(&mut self) {
        self.uart.disable(|u| {
            u.set_interrupts(lpuart::Interrupts::RECEIVE_FULL | lpuart::Interrupts::OVERRUN);
        });
    }

    pub fn try_read(&mut self) -> Result<Option<u8>, GpsUartRxError> {
        let (stat, fifo) = self.registers();
        let status = decode_status(stat, fifo);
        // Never use HAL status() for this decision: an idle transmitter would
        // falsely trigger recovery and continuously destroy GPS packets.
        if status.contains(lpuart::Status::OVERRUN) {
            self.overrun_errors = self.overrun_errors.saturating_add(1);
            self.last_error_status = stat;
            // Drain the data register too; FIFO flush alone need not clear it.
            let _ = self.uart.read_data();
            self.uart.flush_fifo(lpuart::Direction::Rx);
            self.uart.clear_status(
                lpuart::Status::OVERRUN
                    | lpuart::Status::FRAME_ERROR
                    | lpuart::Status::PARITY_ERROR
                    | lpuart::Status::NOISY,
            );
            return Err(GpsUartRxError::Overrun);
        }
        // RX FIFO is disabled, so RDRF means exactly one readable byte. Avoid
        // reading DATA when empty and creating a receive-underflow flag ourselves.
        if !status.contains(lpuart::Status::RECEIVE_FULL) {
            return Ok(None);
        }
        self.uart.try_read().map_err(|flags| {
            self.data_errors = self.data_errors.saturating_add(1);
            self.last_error_status = stat;
            self.last_data_error_flags = flags.bits();
            self.uart.clear_status(
                lpuart::Status::FRAME_ERROR | lpuart::Status::PARITY_ERROR | lpuart::Status::NOISY,
            );
            GpsUartRxError::ReceiveFlags(flags.bits())
        })
    }

    pub fn try_write(&mut self, byte: u8) -> bool {
        self.uart.try_write(byte)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn idle_tx_and_rx_fifo_flags_are_not_receive_errors() {
        let stat = ral::lpuart::STAT::TDRE::mask | ral::lpuart::STAT::TC::mask;
        for empty in [
            0,
            ral::lpuart::FIFO::TXEMPT::mask,
            ral::lpuart::FIFO::RXEMPT::mask,
            ral::lpuart::FIFO::TXEMPT::mask | ral::lpuart::FIFO::RXEMPT::mask,
        ] {
            let fifo = empty | ral::lpuart::FIFO::TXFE::mask;
            let status = decode_status(stat, fifo);
            assert!(!status.intersects(
                lpuart::Status::OVERRUN
                    | lpuart::Status::NOISY
                    | lpuart::Status::FRAME_ERROR
                    | lpuart::Status::PARITY_ERROR
            ));
            assert!(status.contains(lpuart::Status::TRANSMIT_EMPTY));
        }
        // Exact alias that caused ~886k false overrun recoveries per second.
        let broken =
            lpuart::Status::from_bits_truncate(stat | (ral::lpuart::FIFO::TXEMPT::mask >> 4));
        assert!(broken.contains(lpuart::Status::OVERRUN));
    }

    #[test]
    fn real_receive_errors_and_ready_flag_survive_status_decoding() {
        for error in [
            lpuart::Status::OVERRUN,
            lpuart::Status::NOISY,
            lpuart::Status::FRAME_ERROR,
            lpuart::Status::PARITY_ERROR,
        ] {
            for fifo in [0, ral::lpuart::FIFO::TXEMPT::mask] {
                let status = decode_status((error | lpuart::Status::RECEIVE_FULL).bits(), fifo);
                assert!(status.contains(error | lpuart::Status::RECEIVE_FULL));
                assert_eq!(
                    status.contains(lpuart::Status::OVERRUN),
                    error == lpuart::Status::OVERRUN
                );
            }
        }
    }

    #[test]
    fn fifo_overflow_underflow_keep_their_own_status_bits() {
        let status = decode_status(
            0,
            ral::lpuart::FIFO::RXUF::mask
                | ral::lpuart::FIFO::TXOF::mask
                | ral::lpuart::FIFO::RXEMPT::mask
                | ral::lpuart::FIFO::TXEMPT::mask,
        );
        assert_eq!(
            status,
            lpuart::Status::RECEIVE_UNDERFLOW | lpuart::Status::TRANSMIT_OVERFLOW
        );
    }
}
