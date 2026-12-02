use std::vec;

use super::*;

/// Each getter reads its own register, so no two are crossed and none reads a constant.
#[test]
fn an_identity_reads_back_each_register_it_holds() {
    let identity = Identity {
        version_identification: 0x5342_270a,
        hardware_configuration: 0x0c4c_4c81,
        user_identification: 0x0700_0003,
        queue_threshold: 0x0020_0010,
        card_detect: 0x0000_0002,
        host_control: 0x0200_0010,
        power_enable: 0x0000_0003,
        clock_divider: 0x0000_003f,
        clock_enable: 0x0001_0001,
        card_type: 0x0001_0000,
    };
    let read = [
        identity.version_identification(),
        identity.hardware_configuration(),
        identity.user_identification(),
        identity.queue_threshold(),
        identity.card_detect(),
        identity.host_control(),
        identity.power_enable(),
        identity.clock_divider(),
        identity.clock_enable(),
        identity.card_type(),
    ];
    assert_eq!(
        read,
        [
            0x5342_270a,
            0x0c4c_4c81,
            0x0700_0003,
            0x0020_0010,
            0x0000_0002,
            0x0200_0010,
            0x0000_0003,
            0x0000_003f,
            0x0001_0001,
            0x0001_0000,
        ]
    );
}

/// The `VisionFive` 2's controllers run from 50 megahertz (`assigned-clock-rates` in mainline
/// and the vendor branch head).
#[test]
fn the_identification_and_transfer_dividers_from_50_megahertz() {
    let d = clock_divider(50_000_000, 400_000).unwrap();
    assert_eq!(d, 63);
    assert!(card_clock_hertz(50_000_000, d) <= 400_000);
    assert_eq!(clock_divider(50_000_000, 50_000_000), Some(0));
    assert_eq!(clock_divider(50_000_000, 25_000_000), Some(1));
}

#[test]
fn the_divider_never_runs_the_card_faster_than_asked() {
    for base in [24_000_000u32, 50_000_000, 100_000_000, 200_000_000] {
        for target in [100_000u32, 400_000, 12_500_000, 25_000_000, 52_000_000] {
            if let Some(d) = clock_divider(base, target) {
                assert!(card_clock_hertz(base, d) <= target, "{base} {target} {d}");
            }
        }
    }
    // Every target the card could be asked for, at the base the VisionFive 2 runs: exhaustive rather
    // than a Kani harness, because two symbolic 32-bit divisions ran past twelve minutes
    // without finishing on 2026-10-06 and the domain that matters here is fifty million.
    // Under Miri the fifty million take over two hours, so it strides by 9,973 (prime) and
    // adds the edges: the slowest rate the field reaches and the base itself.
    let base = 50_000_000;
    let stride = if cfg!(miri) { 9_973 } else { 1 };
    let targets = (1..=base)
        .step_by(stride)
        .chain(97_000..=99_000)
        .chain(base - 1_000..=base);
    for target in targets {
        if let Some(d) = clock_divider(base, target) {
            assert!(card_clock_hertz(base, d) <= target, "{target} {d}");
            // And it is the fastest that does not exceed: one divider less would, in exact
            // arithmetic (the rate itself is floored, so compare the products).
            if d > 1 {
                assert!(2 * u64::from(d - 1) * u64::from(target) < u64::from(base));
            }
        }
    }
    // The widest divider the field holds is 255 itself: 51 MHz to 100 kHz needs exactly it.
    assert_eq!(clock_divider(51_000_000, 100_000), Some(255));
    // 50 MHz cannot be divided below 98 kHz.
    assert_eq!(clock_divider(50_000_000, 90_000), None);
    assert_eq!(clock_divider(50_000_000, 0), None);
}

#[test]
fn a_queue_step_moves_what_is_there_and_never_more_than_is_owed() {
    let filled = |n: u32| n << 17;
    assert_eq!(queue_step(filled(8), 32, false, 4096), 32);
    assert_eq!(queue_step(filled(8), 32, true, 4096), 96);
    assert_eq!(queue_step(filled(8), 32, false, 12), 12);
    // A count above the depth (a confused STATUS) cannot overrun a write.
    assert_eq!(queue_step(filled(0x1fff), 32, true, 4096), 0);
    assert_eq!(queue_step(filled(0x1fff), 32, false, 4096), 128);
}

// The sequences below run against `simulator`, which models the contract and, through its knobs, the
// ways silicon can break it: a reset or a clock update that never completes, an answer that
// takes time on the wire, a card that stalls or ends a transfer early, a confused `STATUS_REGISTER`.

use std::sync::mpsc;
use std::time::Duration;
use std::vec::Vec;

use crate::command::{Command, Data, Response, SEND_INTERFACE_CONDITION, WRITE_BLOCK};
use crate::sd::{self, BlockTransferError};
use crate::simulator::{CardKind, Fault, SimulatedHostController};

fn take(simulator: SimulatedHostController) -> HostController<SimulatedHostController> {
    let depth = u32::try_from(simulator.queue_depth_words()).unwrap();
    HostController::new(simulator, 50_000_000, Some(depth))
        .unwrap()
        .0
}

/// Runs `f` on a worker and fails if it has not returned in ten seconds. A wait whose deadline
/// never fires spins forever, and this turns that into a named failure rather than a hung test.
fn within_ten_seconds<T: Send + 'static>(f: impl FnOnce() -> T + Send + 'static) -> T {
    let (sender, receiver) = mpsc::channel();
    std::thread::spawn(move || {
        let _ = sender.send(f());
    });
    receiver
        .recv_timeout(Duration::from_secs(10))
        .expect("the driver neither returned nor gave up: a deadline never fired")
}

/// Each register the firmware left lands in its own named field of the identity.
#[test]
fn the_identity_names_each_register_the_firmware_left() {
    let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
    for (offset, value) in [
        (registers::CONTROL_REGISTER, 0x0200_0010),
        (registers::POWER_ENABLE_REGISTER, 0x1),
        (registers::CLOCK_DIVIDER_REGISTER, 0x3f),
        (registers::CLOCK_ENABLE_REGISTER, 0x1_0001),
        (registers::CARD_TYPE_REGISTER, 0x1),
    ] {
        simulator.write(offset, value);
    }
    let (_, id) = HostController::new(simulator, 50_000_000, Some(32)).unwrap();
    assert_eq!(id.host_control, 0x0200_0010);
    assert_eq!(id.power_enable, 0x1);
    assert_eq!(id.clock_divider, 0x3f);
    assert_eq!(id.clock_enable, 0x1_0001);
    assert_eq!(id.card_type, 0x1);
}

#[test]
fn reset_clears_the_enables_keeps_other_bits_and_asks_for_all_three_resets() {
    let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
    // Firmware left the DMA and interrupt enables on, bit 8, which is not the driver's, and a
    // card read threshold.
    let firmware = registers::CONTROL_USE_INTERNAL_DIRECT_MEMORY_ACCESS_CONTROLLER
        | registers::CONTROL_DIRECT_MEMORY_ACCESS_ENABLE
        | registers::CONTROL_INTERRUPT_ENABLE
        | 1 << 8;
    h.registers_mut()
        .write(registers::CONTROL_REGISTER, firmware);
    h.registers_mut().write(
        registers::CARD_THRESHOLD_CONTROL_REGISTER,
        512 << 16 | registers::CARD_THRESHOLD_CONTROL_READ_THRESHOLD_ENABLE,
    );
    h.registers_mut().writes.clear();
    h.reset().unwrap();
    assert_eq!(
        h.registers_mut().writes,
        [
            (registers::CLOCK_ENABLE_REGISTER, 0),
            (
                registers::CONTROL_REGISTER,
                1 << 8 | registers::CONTROL_ALL_RESETS_MASK
            ),
            (
                registers::BUS_MODE_REGISTER,
                registers::BUS_MODE_SOFTWARE_RESET
            ),
            (
                registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER,
                registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_ALL_MASK
            ),
            (registers::INTERRUPT_MASKING_REGISTER, 0),
            (registers::RAW_INTERRUPT_STATUS_REGISTER, 0xffff_ffff),
            (registers::TIMEOUT_REGISTER, 0xffff_ffff),
            (registers::CARD_TYPE_REGISTER, 0),
            (
                registers::QUEUE_THRESHOLD_REGISTER,
                registers::queue_threshold_for_programmed_io(32)
            ),
            (registers::CARD_THRESHOLD_CONTROL_REGISTER, 0),
        ]
    );
    // A FIFO reset still in flight when the driver starts is asked for again, not toggled off.
    let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
    h.registers_mut()
        .write(registers::CONTROL_REGISTER, registers::CONTROL_QUEUE_RESET);
    h.registers_mut().writes.clear();
    h.reset().unwrap();
    assert_eq!(
        h.registers_mut().writes[1],
        (
            registers::CONTROL_REGISTER,
            registers::CONTROL_ALL_RESETS_MASK
        )
    );
}

#[test]
fn a_reset_that_never_clears_is_reported_with_the_word_read() {
    let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
    simulator.reset_stuck = true;
    let mut h = take(simulator);
    assert_eq!(
        h.reset(),
        Err(Error::ControlResetStuck {
            last_read: registers::CONTROL_ALL_RESETS_MASK
        })
    );
}

#[test]
fn power_and_bus_width_land_in_their_registers() {
    let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
    h.power_on();
    assert_eq!(h.registers_mut().peek(registers::POWER_ENABLE_REGISTER), 1);
    for (width, card_type) in [
        (4, registers::CARD_TYPE_4_BIT_BUS),
        (8, registers::CARD_TYPE_8_BIT_BUS),
        (1, 0),
        (2, 0),
    ] {
        h.set_bus_width(width);
        assert_eq!(
            h.registers_mut().peek(registers::CARD_TYPE_REGISTER),
            card_type,
            "width {width}"
        );
    }
}

#[test]
fn a_clock_update_the_controller_never_takes_is_an_error() {
    let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
    simulator.clock_stuck = true;
    let mut h = take(simulator);
    assert_eq!(h.set_clock(400_000), Err(Error::ClockUpdate));
}

/// A reading that lands exactly on the deadline is still inside it: the wait checks once more
/// before it gives up, and only a reading past the deadline ends it.
#[test]
fn a_reading_exactly_at_the_deadline_is_still_inside_it() {
    let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
    let deadline_microseconds = 10;
    let mut checks = 0;
    let met = h.is_condition_met_within(deadline_microseconds, |_| {
        checks += 1;
        checks == deadline_microseconds + 2
    });
    assert!(met);
    assert_eq!(checks, deadline_microseconds + 2);
}

/// A clock that advances seven microseconds a read never lands on the deadline exactly, as a
/// real one need not, so the give-up test has to be a comparison past it.
#[test]
#[cfg_attr(
    miri,
    ignore = "a ten-second wall-clock watchdog; the interpreted spin to the simulated deadline outlasts it"
)]
fn a_card_busy_forever_is_reported_once_the_deadline_has_passed() {
    let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
    simulator.busy_forever = true;
    simulator.clock_step = 7;
    assert_ne!(BUSY_DEADLINE_MICROSECONDS % 7, 0);
    let mut h = take(simulator);
    assert_eq!(
        within_ten_seconds(move || h.wait_not_busy(Error::BusyAfterCommand { command: 24 })),
        Err(Error::BusyAfterCommand { command: 24 })
    );
}

/// On silicon a command takes time on the wire, so `CD` and the response words land some polls
/// after the write to `CMD`. The driver must wait for `CD` before it reads either.
#[test]
fn the_response_is_read_only_once_the_command_is_done() {
    let mut simulator = SimulatedHostController::new(CardKind::SdHighCapacity, 2048, 32);
    simulator.late_answer = 3;
    let mut h = take(simulator);
    h.send_command(&Command::new(0, 0, Response::None)).unwrap();
    let echo = h
        .send_command(&Command::new(SEND_INTERFACE_CONDITION, 0x1aa, Response::R7))
        .unwrap();
    assert_eq!(echo[0] & 0xfff, 0x1aa);
    let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
    simulator.late_answer = 3;
    let mut h = take(simulator);
    assert_eq!(
        h.send_command(&Command::new(SEND_INTERFACE_CONDITION, 0x1aa, Response::R7)),
        Err(Error::NoResponse {
            command: SEND_INTERFACE_CONDITION
        })
    );
}

#[test]
fn a_response_crc_error_is_a_bad_response() {
    let mut simulator = SimulatedHostController::new(CardKind::SdHighCapacity, 2048, 32);
    simulator.faults = vec![(SEND_INTERFACE_CONDITION, 0, Fault::BadCrc)];
    let mut h = take(simulator);
    h.send_command(&Command::new(0, 0, Response::None)).unwrap();
    assert!(matches!(
        h.send_command(&Command::new(SEND_INTERFACE_CONDITION, 0x1aa, Response::R7)),
        Err(Error::BadResponse { command: SEND_INTERFACE_CONDITION, status: s }) if s & registers::RAW_INTERRUPT_RESPONSE_CRC_ERROR != 0
    ));
}

/// Before a data command the FIFO is reset and the reset waited for, and the card read
/// threshold is left off: a 512-byte one in the `VisionFive` 2's 32-word FIFO is what overran its first
/// read. Bit 8 of `CONTROL_REGISTER`, left by firmware, makes a wait that tested anything but the reset
/// bits never finish.
#[test]
fn a_data_command_resets_the_queue_and_leaves_the_threshold_off() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    h.registers_mut().write(registers::CONTROL_REGISTER, 1 << 8);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().writes.clear();
    let mut block = [0u8; 512];
    sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0).unwrap();
    let read = core::mem::take(&mut h.registers_mut().writes);
    assert!(
        !read
            .iter()
            .any(|&(o, _)| o == registers::CARD_THRESHOLD_CONTROL_REGISTER)
    );
    assert!(read.contains(&(
        registers::CONTROL_REGISTER,
        1 << 8 | registers::CONTROL_QUEUE_RESET
    )));
    sd::write_blocks(&mut h, &card, 1, block.as_chunks().0).unwrap();
    let write = &h.registers_mut().writes;
    assert!(
        !write
            .iter()
            .any(|&(o, _)| o == registers::CARD_THRESHOLD_CONTROL_REGISTER)
    );
    assert!(write.contains(&(
        registers::CONTROL_REGISTER,
        1 << 8 | registers::CONTROL_QUEUE_RESET
    )));
    // A FIFO reset that never clears stops the command before it is sent.
    h.registers_mut().reset_stuck = true;
    assert!(matches!(
        sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0),
        Err(BlockTransferError::Host(Error::ControlResetStuck { .. }))
    ));
}

/// A reset bit already set when a data command starts (left by firmware, or by an earlier
/// reset not yet cleared) must still be written set: the driver sets the bit, it does not
/// toggle it.
#[test]
fn a_queue_reset_bit_already_set_is_written_set() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut()
        .write(registers::CONTROL_REGISTER, registers::CONTROL_QUEUE_RESET);
    h.registers_mut().writes.clear();
    let mut block = [0u8; 512];
    sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0).unwrap();
    let read = &h.registers_mut().writes;
    assert!(read.contains(&(registers::CONTROL_REGISTER, registers::CONTROL_QUEUE_RESET)));
}

/// The size and direction checks come before anything is sent, so an empty slot (which would
/// answer `NoResponse` to anything sent) shows that nothing was.
#[test]
fn a_buffer_or_direction_that_does_not_match_the_command_is_refused_unsent() {
    let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
    let one = |write| Data {
        block_bytes: 512,
        blocks: 1,
        is_write: write,
    };
    let read = Command::with_data(17, 0, Response::R1, one(false));
    let write = Command::with_data(WRITE_BLOCK, 0, Response::R1, one(true));
    let mut buffer = [0u8; 1024];
    assert_eq!(
        h.read_data(&write, &mut buffer[..512]),
        Err(Error::WrongDirection {
            command: WRITE_BLOCK
        })
    );
    assert_eq!(
        h.read_data(&read, &mut buffer),
        Err(Error::BufferLength {
            command: 17,
            data_bytes: 512,
            buffer_bytes: 1024
        })
    );
    assert_eq!(
        h.write_data(&read, &buffer[..512]),
        Err(Error::WrongDirection { command: 17 })
    );
    assert_eq!(
        h.write_data(&write, &buffer),
        Err(Error::BufferLength {
            command: WRITE_BLOCK,
            data_bytes: 512,
            buffer_bytes: 1024
        })
    );
    let six = Data {
        block_bytes: 6,
        blocks: 1,
        is_write: false,
    };
    let partial = Command::with_data(17, 0, Response::R1, six);
    assert_eq!(
        h.read_data(&partial, &mut buffer[..6]),
        Err(Error::PartialWord {
            command: 17,
            data_bytes: 6
        })
    );
    assert!(h.into_registers().commands.is_empty());
}

/// A card that stops moving data is a timeout naming exactly the bytes still owed: the first
/// 128 moved (a 32-word FIFO's worth), and for a write a second 128 sits in the full FIFO.
#[test]
#[cfg_attr(
    miri,
    ignore = "spins the driver to its simulated data deadline twice; seventeen minutes under Miri"
)]
fn a_stalled_transfer_times_out_owing_what_did_not_move() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().stall_after = Some(128);
    let mut block = [0u8; 512];
    assert!(matches!(
        sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0),
        Err(BlockTransferError::Host(Error::DataTimeout {
            command: 17,
            bytes_owed: 384,
            ..
        }))
    ));
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().stall_after = Some(128);
    assert!(matches!(
        sd::write_blocks(&mut h, &card, 1, block.as_chunks().0),
        Err(BlockTransferError::Host(Error::DataTimeout {
            command: 24,
            bytes_owed: 256,
            ..
        }))
    ));
}

/// A card that raises `DTO` having sent only part of a read leaves nothing to move and nothing
/// coming: the driver must wait out the deadline, not spin on an end that has no data.
#[test]
#[cfg_attr(
    miri,
    ignore = "a ten-second wall-clock watchdog; the interpreted spin to the simulated deadline outlasts it"
)]
fn a_read_the_card_ends_early_times_out_rather_than_spinning() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().stall_after = Some(128);
    h.registers_mut().end_early = true;
    let r = within_ten_seconds(move || {
        let mut block = [0u8; 512];
        sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0)
    });
    assert!(matches!(
        r,
        Err(BlockTransferError::Host(Error::DataTimeout {
            command: 17,
            bytes_owed: 384,
            ..
        }))
    ));
}

/// A 48-word FIFO does not divide a 512-byte block, so the last step of a transfer is shorter
/// than the FIFO: each step must move what is owed, not what fits. The read half is with a
/// `STATUS_REGISTER` that says the FIFO is full whatever it holds, which `queue_step` exists to survive.
#[test]
fn the_last_queue_step_moves_only_what_is_owed() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        48,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    let data: Vec<u8> = (0..512).map(|i| (i % 253) as u8).collect();
    sd::write_blocks(&mut h, &card, 5, data.as_chunks().0).unwrap();
    h.registers_mut().overreport_fill = true;
    let mut back = [0u8; 512];
    sd::read_blocks(&mut h, &card, 5, back.as_chunks_mut().0).unwrap();
    assert_eq!(back[..], data[..]);
}

/// Each batch of words a write moves into the FIFO is answered by clearing the transmit
/// request and nothing else: `RINTSTS` clears what is written to it, so clearing more would
/// lose a status the driver has not looked at yet, and clearing less would leave the request
/// standing for words already moved.
#[test]
fn a_write_clears_only_the_transmit_request_after_each_batch() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().writes.clear();
    sd::write_blocks(&mut h, &card, 1, ([0xa5; 1024]).as_chunks().0).unwrap();
    // The FIFO's own writes are not recorded, so what follows the data command, up to the
    // next command's clearing, is one clearing per batch: 256 words in batches of the depth.
    let writes = &h.registers_mut().writes;
    let data_command = writes
        .iter()
        .position(|&(offset, value)| {
            offset == registers::COMMAND_REGISTER && value & registers::COMMAND_DATA_EXPECTED != 0
        })
        .unwrap();
    let mut expected = std::vec![
        (
            registers::RAW_INTERRUPT_STATUS_REGISTER,
            registers::RAW_INTERRUPT_TRANSMIT_QUEUE_DATA_REQUEST
        );
        8
    ];
    expected.push((
        registers::RAW_INTERRUPT_STATUS_REGISTER,
        registers::RAW_INTERRUPT_ALL_MASK,
    ));
    assert_eq!(writes[data_command + 1..data_command + 10], expected[..]);
}

/// A controller whose `STATUS` claims a full FIFO, on a card that stalls mid-read, must not be
/// drained on the count alone: only the receive request, or the transfer's end, says there are
/// words to take. A driver that read on the count would take words that never came and report
/// nothing owed; this one waits out the deadline owing what did not move.
#[test]
fn a_full_queue_count_without_a_request_or_the_end_moves_nothing() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().stall_after = Some(128);
    h.registers_mut().overreport_fill = true;
    let mut block = [0u8; 512];
    assert!(matches!(
        sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0),
        Err(BlockTransferError::Host(Error::DataTimeout {
            command: 17,
            bytes_owed: 384,
            ..
        }))
    ));
}

/// An error that ends a write's data phase is reported, and at once: not after the deadline a
/// transfer that never ends would wait out.
#[test]
fn a_data_error_at_the_end_of_a_write_is_reported_promptly() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().crc_error_at_end = true;
    let start = h.registers_mut().now_microseconds();
    assert!(matches!(
        sd::write_blocks(&mut h, &card, 1, ([0u8; 512]).as_chunks().0),
        Err(BlockTransferError::Host(Error::Data { command: 24, status: raw_interrupt_status })) if raw_interrupt_status & registers::RAW_INTERRUPT_DATA_CRC_ERROR != 0
    ));
    assert!(h.registers_mut().now_microseconds() - start < DATA_DEADLINE_MICROSECONDS);
}

/// The same for a read whose data phase fails its CRC: the wait for the FIFO ends on the error.
#[test]
fn a_data_error_during_a_read_ends_the_wait_at_once() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().fail_next_read_crc = true;
    let start = h.registers_mut().now_microseconds();
    let mut block = [0u8; 512];
    assert!(matches!(
        sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0),
        Err(BlockTransferError::Host(Error::Data { command: 17, .. }))
    ));
    assert!(h.registers_mut().now_microseconds() - start < DATA_DEADLINE_MICROSECONDS);
}

/// A multi-block transfer is over when the automatic `CMD12` is, which can land after `DTO`.
#[test]
fn a_multi_block_transfer_waits_for_the_automatic_stop() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().late_automatic_command_done = 5;
    let mut blocks = [0u8; 4 * 512];
    sd::read_blocks(&mut h, &card, 1, blocks.as_chunks_mut().0).unwrap();
    assert_ne!(
        h.registers_mut()
            .peek(registers::RAW_INTERRUPT_STATUS_REGISTER)
            & registers::RAW_INTERRUPT_AUTOMATIC_COMMAND_DONE,
        0
    );
}

/// The busy deadline is the caller's to lengthen: a card busy for longer than the default but
/// shorter than the deadline set is waited out, and the wait gives up only past the one set.
#[test]
fn a_longer_busy_deadline_is_waited_out_and_a_shorter_one_is_not() {
    let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
    simulator.busy_forever = true;
    simulator.clock_step = 1_000;
    let mut h = take(simulator);
    let mut deadlines = Deadlines::default();
    assert_eq!(deadlines.busy_microseconds, BUSY_DEADLINE_MICROSECONDS);
    deadlines.busy_microseconds = 3 * BUSY_DEADLINE_MICROSECONDS;
    h.set_deadlines(deadlines);
    let start = h.registers_mut().now_microseconds();
    assert_eq!(
        h.wait_not_busy(Error::BusyAfterCommand { command: 24 }),
        Err(Error::BusyAfterCommand { command: 24 })
    );
    assert!(h.registers_mut().now_microseconds() - start > 3 * BUSY_DEADLINE_MICROSECONDS);
    deadlines.busy_microseconds = 10_000;
    h.set_deadlines(deadlines);
    let start = h.registers_mut().now_microseconds();
    assert_eq!(
        h.wait_not_busy(Error::BusyAfterCommand { command: 24 }),
        Err(Error::BusyAfterCommand { command: 24 })
    );
    assert!(h.registers_mut().now_microseconds() - start < BUSY_DEADLINE_MICROSECONDS);
}

/// Firmware may hand over the controller with the IDMAC enabled and its status raised. A reset
/// leaves `BUS_MODE_REGISTER` clear and `IDSTS` empty, and an IDMAC reset that never clears is
/// reported with the `BUS_MODE_REGISTER` word.
#[test]
fn a_reset_resets_the_internal_direct_memory_access_controller_too() {
    let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
    h.registers_mut().write(
        registers::BUS_MODE_REGISTER,
        registers::BUS_MODE_INTERNAL_DIRECT_MEMORY_ACCESS_ENABLE | registers::BUS_MODE_FIXED_BURST,
    );
    h.registers_mut().poke(
        registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER,
        registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_RECEIVE_INTERRUPT
            | registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_NORMAL_INTERRUPT_SUMMARY,
    );
    h.reset().unwrap();
    assert_eq!(h.registers_mut().peek(registers::BUS_MODE_REGISTER), 0);
    assert_eq!(
        h.registers_mut()
            .peek(registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER),
        0
    );

    let mut simulator = SimulatedHostController::new(CardKind::Empty, 1, 32);
    simulator.bus_mode_resets_cleared = Some(0);
    let mut h = take(simulator);
    assert_eq!(
        h.reset(),
        Err(Error::BusModeResetStuck {
            last_read: registers::BUS_MODE_SOFTWARE_RESET
        })
    );
}

/// With 64-bit addressing (`HCON` bit 27) `IDSTS` sits one word higher, and a reset clears it
/// there, leaving the 32-bit address alone (it is the upper descriptor list base).
#[test]
fn a_reset_clears_the_internal_direct_memory_access_status_where_64_bit_addressing_puts_it() {
    let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
    h.hardware_configuration |= 1 << 27;
    h.registers_mut().poke(
        registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_64_BIT_ADDRESSING_REGISTER,
        registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_RECEIVE_INTERRUPT,
    );
    h.registers_mut().writes.clear();
    h.reset().unwrap();
    let writes = h.registers_mut().writes.clone();
    assert!(writes.contains(&(
        registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_64_BIT_ADDRESSING_REGISTER,
        registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_ALL_MASK
    )));
    assert!(
        !writes
            .iter()
            .any(|&(offset, _)| offset == registers::INTERNAL_DIRECT_MEMORY_ACCESS_STATUS_REGISTER)
    );
}

/// A controller with an external DMA interface has no IDMAC registers, and a reset leaves
/// them alone.
#[test]
fn a_reset_leaves_the_internal_direct_memory_access_registers_alone_without_one() {
    let mut h = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
    h.hardware_configuration |= 1 << 16;
    h.registers_mut().writes.clear();
    h.reset().unwrap();
    assert!(
        !h.registers_mut()
            .writes
            .iter()
            .any(|&(offset, _)| offset == registers::BUS_MODE_REGISTER)
    );
}

/// `CDETECT` is read on each call, so a card taken out after `new` reads as gone.
#[test]
fn card_presence_is_read_each_time_it_is_asked() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        1024,
        32,
    ));
    assert!(h.is_card_present());
    h.registers_mut().write(registers::CARD_DETECT_REGISTER, 1);
    assert!(!h.is_card_present());
    let mut empty = take(SimulatedHostController::new(CardKind::Empty, 1, 32));
    assert!(!empty.is_card_present());
}

/// A read whose data phase reports the read data timeout is a `DataTimeout`, not a `Data`
/// error, and is reported at once rather than after the driver's own deadline.
#[test]
fn a_read_data_timeout_is_reported_as_a_timeout() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().fail_next_read_timeout = true;
    let start = h.registers_mut().now_microseconds();
    let mut block = [0u8; 512];
    assert!(matches!(
        sd::read_blocks(&mut h, &card, 1, block.as_chunks_mut().0),
        Err(BlockTransferError::Host(Error::DataTimeout { command: 17, status: raw_interrupt_status, bytes_owed: 512 }))
            if raw_interrupt_status & registers::RAW_INTERRUPT_DATA_READ_TIMEOUT != 0
    ));
    assert!(h.registers_mut().now_microseconds() - start < DATA_DEADLINE_MICROSECONDS);
}

/// **A failed multi-block read leaves the card in the transfer state.** The card stays in its
/// sending state after the error, and the controller sends no automatic stop for a data phase
/// it did not finish, so the driver sends `CMD12` itself; the next read then succeeds. A
/// failed single-block read needs no stop, and gets none.
#[test]
fn a_failed_multiple_block_read_is_stopped_and_the_next_read_succeeds() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().storage[9][0] = 0x5a;
    h.registers_mut().fail_next_read_crc = true;
    h.registers_mut().commands.clear();
    let mut blocks = [0u8; 4 * 512];
    assert!(matches!(
        sd::read_blocks(&mut h, &card, 8, blocks.as_chunks_mut().0),
        Err(BlockTransferError::Host(Error::Data { command: 18, .. }))
    ));
    assert_eq!(h.registers_mut().commands, [(18, 8), (12, 0)]);
    sd::read_blocks(&mut h, &card, 8, blocks.as_chunks_mut().0).unwrap();
    assert_eq!(blocks[512], 0x5a);

    h.registers_mut().fail_next_read_crc = true;
    h.registers_mut().commands.clear();
    let mut block = [0u8; 512];
    assert!(sd::read_blocks(&mut h, &card, 8, block.as_chunks_mut().0).is_err());
    assert_eq!(h.registers_mut().commands, [(17, 8)]);
}

/// The same for a multi-block write whose data phase ends in an error: `CMD12`, then the
/// next write lands.
#[test]
fn a_failed_multiple_block_write_is_stopped_and_the_next_write_lands() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().crc_error_at_end = true;
    h.registers_mut().commands.clear();
    let data = [0xa5u8; 2 * 512];
    assert!(matches!(
        sd::write_blocks(&mut h, &card, 4, data.as_chunks().0),
        Err(BlockTransferError::Host(Error::Data { command: 25, .. }))
    ));
    assert_eq!(h.registers_mut().commands, [(25, 4), (12, 0)]);
    h.registers_mut().crc_error_at_end = false;
    sd::write_blocks(&mut h, &card, 4, data.as_chunks().0).unwrap();
    assert_eq!(h.registers_mut().storage[5][0], 0xa5);
}

/// A multi-block transfer that finished has had the controller's automatic stop, so a
/// failure after it (here the card's status check) sends no second `CMD12`.
#[test]
fn a_finished_multiple_block_transfer_gets_no_second_stop() {
    let mut h = take(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        2048,
        32,
    ));
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().commands.clear();
    let mut blocks = [0u8; 2 * 512];
    sd::read_blocks(&mut h, &card, 1, blocks.as_chunks_mut().0).unwrap();
    assert_eq!(h.registers_mut().commands, [(18, 1), (12, 0)]);
}
