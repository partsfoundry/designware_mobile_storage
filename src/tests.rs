//! The crate's host tests, kept out of `lib.rs` so the crate root stays an index of its modules as
//! the tests grow.

use std::vec;
use std::vec::Vec;

use crate::card;
use crate::host_controller::{Error, HostController};
use crate::sd::{self, BLOCK_BYTES, BlockTransferError, InitializationError};
use crate::simulator::{CardKind, SimulatedHostController};

fn host(kind: CardKind, blocks: usize) -> HostController<SimulatedHostController> {
    let (h, id) = HostController::new(
        SimulatedHostController::new(kind, blocks, 32),
        50_000_000,
        Some(32),
    )
    .unwrap();
    assert_eq!(id.version_id, crate::simulator::SIMULATED_VERSION_ID);
    h
}

fn master_boot_record_card(blocks: usize, first: u32) -> SimulatedHostController {
    let mut s = SimulatedHostController::new(CardKind::SdHighCapacity, blocks, 32);
    let m = &mut s.storage[0];
    m[446 + 4] = 0x0b;
    m[446 + 8..446 + 12].copy_from_slice(&first.to_le_bytes());
    m[446 + 12..446 + 16].copy_from_slice(&(blocks as u32 - first).to_le_bytes());
    m[510] = 0x55;
    m[511] = 0xaa;
    let fat = &mut s.storage[first as usize];
    fat[82..90].copy_from_slice(b"FAT32   ");
    fat[510] = 0x55;
    fat[511] = 0xaa;
    s
}

#[test]
fn a_high_capacity_sd_card_is_identified_selected_and_widened_in_the_specification_order() {
    let mut h = host(CardKind::SdHighCapacity, 8192);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    assert_eq!(card.kind, sd::CardKind::SdHighCapacity);
    assert!(card.block_addressed);
    assert_eq!(card.blocks, 8192);
    assert_eq!(
        (card.bus_width, card.clock_hertz),
        (sd::BusWidth::Four, 25_000_000)
    );
    assert_eq!(&card.card_id.name[..5], b"TEST1");
    let simulator = h.into_registers();
    let order: Vec<u8> = simulator.commands.iter().map(|c| c.0).collect();
    // CMD0, CMD8, then ACMD41 until ready (three busy polls), CID, RCA, CSD, select, ACMD6,
    // block length.
    assert_eq!(
        order,
        [0, 8, 55, 41, 55, 41, 55, 41, 55, 41, 2, 3, 9, 7, 55, 6, 16]
    );
    assert!(
        !simulator.clockless_command,
        "a command went out with the card clock off"
    );
}

#[test]
fn an_old_sd_card_is_byte_addressed_and_an_embedded_multimedia_card_is_told_apart_by_its_silence() {
    let mut h = host(CardKind::SdVersion1, 4096);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    assert_eq!(card.kind, sd::CardKind::SdVersion1);
    assert!(!card.block_addressed);
    assert_eq!(card.block_address_argument(3), Some(3 * 512));

    let mut h = host(CardKind::MultimediaCard, 16_384);
    let card = sd::identify(&mut h, sd::BusWidth::Eight).unwrap();
    assert_eq!(card.kind, sd::CardKind::MultimediaCard);
    assert_eq!(
        card.relative_card_address,
        sd::MULTIMEDIA_CARD_RELATIVE_CARD_ADDRESS
    );
    assert!(card.block_addressed);
    // The size came from EXT_CSD, not the CSD's placeholder.
    assert_eq!(card.blocks, 16_384);
    assert_eq!(card.bus_width, sd::BusWidth::One);
}

#[test]
fn an_empty_slot_is_no_card_not_a_hang() {
    let mut h = host(CardKind::Empty, 1024);
    assert!(matches!(
        sd::identify(&mut h, sd::BusWidth::Four),
        Err(InitializationError::NoCard(Error::NoResponse {
            command: 1
        }))
    ));
}

#[test]
fn blocks_written_read_back_and_multi_block_transfers_stop_by_themselves() {
    let mut h = host(CardKind::SdHighCapacity, 8192);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    let data: Vec<u8> = (0..8 * BLOCK_BYTES).map(|i| (i * 7 % 251) as u8).collect();
    sd::write_blocks(&mut h, &card, 100, data.as_chunks().0).unwrap();
    let mut back = vec![0u8; 8 * BLOCK_BYTES];
    sd::read_blocks(&mut h, &card, 100, back.as_chunks_mut().0).unwrap();
    assert_eq!(back, data);
    let mut one = [0u8; BLOCK_BYTES];
    sd::read_blocks(&mut h, &card, 103, one.as_chunks_mut().0).unwrap();
    assert_eq!(one[..], data[3 * BLOCK_BYTES..4 * BLOCK_BYTES]);
    let simulator = h.into_registers();
    assert_eq!(simulator.written, (100..108).collect::<Vec<u64>>());
    // CMD25 and CMD18 each followed by the controller's own CMD12; CMD17 not.
    let tail: Vec<u8> = simulator
        .commands
        .iter()
        .rev()
        .take(6)
        .map(|c| c.0)
        .collect();
    assert_eq!(tail, [17, 12, 18, 13, 12, 25]);
}

#[test]
fn a_transfer_that_is_empty_or_does_not_fit_the_card_is_refused_before_anything_is_sent() {
    let mut h = host(CardKind::SdHighCapacity, 8192);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    let sent = h.registers_mut().commands.len();
    let mut buffer = [[0u8; BLOCK_BYTES]; 1];
    assert_eq!(
        sd::read_blocks(&mut h, &card, 8192, &mut buffer),
        Err(BlockTransferError::OutOfRange {
            logical_block_address: 8192,
            blocks: 1
        })
    );
    assert_eq!(
        sd::read_blocks(&mut h, &card, 0, &mut buffer[..0]),
        Err(BlockTransferError::NoBlocks)
    );
    assert_eq!(
        sd::write_blocks(&mut h, &card, 0, &[]),
        Err(BlockTransferError::NoBlocks)
    );
    assert_eq!(
        sd::write_blocks(&mut h, &card, u64::MAX, &buffer),
        Err(BlockTransferError::OutOfRange {
            logical_block_address: u64::MAX,
            blocks: 1
        })
    );
    assert_eq!(h.registers_mut().commands.len(), sent);
}

#[test]
fn a_controller_before_2_40a_reads_through_its_queue_at_0x100_and_gets_no_threshold_write() {
    let simulator = SimulatedHostController::new(CardKind::SdHighCapacity, 8192, 32)
        .with_version_id(0x5342_230a);
    let (mut h, id) = HostController::new(simulator, 50_000_000, Some(32)).unwrap();
    assert_eq!(crate::registers::queue_offset(id.version_id), 0x100);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    let data: Vec<u8> = (0..2 * BLOCK_BYTES).map(|i| (i % 253) as u8).collect();
    sd::write_blocks(&mut h, &card, 7, data.as_chunks().0).unwrap();
    let mut back = vec![0u8; 2 * BLOCK_BYTES];
    // A threshold write to 0x100 here would land in the FIFO and shift every word read.
    sd::read_blocks(&mut h, &card, 7, back.as_chunks_mut().0).unwrap();
    assert_eq!(back, data);
    assert!(!h.into_registers().stray_queue_write);
}

#[test]
fn a_read_whose_tail_is_below_the_watermark_is_drained_on_transfer_over() {
    // 24 words deep: a 128-word block arrives as five fills of 24 and a tail of 8, below the
    // receive watermark of 11, so the tail raises DTO and never RXDR.
    let mut simulator = SimulatedHostController::new(CardKind::SdHighCapacity, 8192, 24);
    simulator.strict_watermark = true;
    simulator.storage[5] = core::array::from_fn(|i| (i % 249) as u8);
    let (mut h, _) = HostController::new(simulator, 50_000_000, Some(24)).unwrap();
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    let mut one = [0u8; BLOCK_BYTES];
    sd::read_blocks(&mut h, &card, 5, one.as_chunks_mut().0).unwrap();
    assert_eq!(one, h.registers_mut().storage[5]);
}

#[test]
fn a_data_crc_error_is_reported_with_its_command() {
    let mut h = host(CardKind::SdHighCapacity, 8192);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().fail_next_read_crc = true;
    let mut buffer = [0u8; BLOCK_BYTES];
    assert!(matches!(
        sd::read_blocks(&mut h, &card, 0, buffer.as_chunks_mut().0),
        Err(BlockTransferError::Host(Error::Data { command: 17, raw_interrupt_status })) if raw_interrupt_status & crate::registers::RAW_INTERRUPT_DATA_CRC_ERROR != 0
    ));
}

/// Identification, sector 0 and the first partition's boot sector are read, a long sequential read
/// follows, and no write command is sent: the order a read-only look at a card takes.
#[test]
fn a_card_is_identified_and_read_through_its_partition_table_without_a_write() {
    let (mut h, _) =
        HostController::new(master_boot_record_card(8192, 2048), 50_000_000, Some(32)).unwrap();
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    let mut sector = [0u8; BLOCK_BYTES];
    sd::read_blocks(&mut h, &card, 0, sector.as_chunks_mut().0).unwrap();
    assert_eq!(sector[510..512], [0x55, 0xaa]);
    assert_eq!(sector[446 + 8..446 + 12], 2048u32.to_le_bytes());
    sd::read_blocks(&mut h, &card, 2048, sector.as_chunks_mut().0).unwrap();
    assert_eq!(sector[510..512], [0x55, 0xaa]);
    assert_eq!(&sector[82..90], b"FAT32   ");
    let mut buffer = vec![0u8; 128 * BLOCK_BYTES];
    // Under Miri each 128-block command costs minutes, so a run reads fewer commands.
    for k in 0..if cfg!(miri) { 2u64 } else { 8 } {
        sd::read_blocks(&mut h, &card, 2048 + 128 * k, buffer.as_chunks_mut().0).unwrap();
    }
    let simulator = h.into_registers();
    assert!(simulator.written.is_empty());
    assert!(
        !simulator.commands.iter().any(|c| matches!(c.0, 24 | 25)),
        "a read-only sequence sent a write command"
    );
}

/// Reading the same blocks at each card clock and multi-block length, identifying the card again
/// before every read, returns the right bytes every time and writes nothing.
#[test]
fn the_same_blocks_read_back_at_every_clock_and_length_after_a_fresh_identification() {
    let simulator = master_boot_record_card(8192, 2048);
    let want = simulator.storage[2048..2048 + 128].concat();
    let (mut h, _) = HostController::new(simulator, 50_000_000, Some(32)).unwrap();
    let mut buffer = vec![0u8; 128 * BLOCK_BYTES];
    let mut reads = 0;
    // Under Miri a long read costs minutes, so a run keeps two clocks and the shorter lengths.
    let (clocks, lengths): (&[u32], &[usize]) = if cfg!(miri) {
        (&[sd::TRANSFER_HERTZ, sd::TRANSFER_HERTZ / 4], &[2, 8, 32])
    } else {
        (
            &[
                sd::TRANSFER_HERTZ,
                sd::TRANSFER_HERTZ / 2,
                sd::TRANSFER_HERTZ / 4,
            ],
            &[2, 8, 32, 128],
        )
    };
    for &hertz in clocks {
        for &blocks in lengths {
            let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
            let card_hertz = h.set_clock(hertz).unwrap();
            assert!(card_hertz <= hertz, "{card_hertz} Hz for {hertz} Hz");
            let destination = &mut buffer[..blocks * BLOCK_BYTES];
            sd::read_blocks(&mut h, &card, 2048, destination.as_chunks_mut().0).unwrap();
            assert_eq!(destination, &want[..blocks * BLOCK_BYTES]);
            reads += 1;
        }
    }
    assert_eq!(reads, clocks.len() * lengths.len());
    assert!(h.into_registers().written.is_empty());
}

/// A multi-block write confined to the sectors before the first partition, read back, then
/// restored: the gap ends as it began and no sector outside it is written.
#[test]
fn a_write_confined_to_the_gap_is_read_back_and_restored_exactly() {
    let mut simulator = master_boot_record_card(8192, 2048);
    // Something already in the gap: the restore must put it back, not zero it.
    simulator.storage[2043][0] = 0x42;
    let before = simulator.storage.clone();
    let (mut h, _) = HostController::new(simulator, 50_000_000, Some(32)).unwrap();
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    // The eight sectors that end where the first partition starts, at 2048.
    let (first, count) = (2040u32, 8u32);
    let bytes = count as usize * BLOCK_BYTES;
    let first = u64::from(first);
    let (mut original, mut pattern, mut back) =
        (vec![0u8; bytes], vec![0u8; bytes], vec![0u8; bytes]);
    sd::read_blocks(&mut h, &card, first, original.as_chunks_mut().0).unwrap();
    for (i, b) in pattern.iter_mut().enumerate() {
        *b = (i as u8).wrapping_mul(31) ^ 0x5a;
    }
    sd::write_blocks(&mut h, &card, first, pattern.as_chunks().0).unwrap();
    sd::read_blocks(&mut h, &card, first, back.as_chunks_mut().0).unwrap();
    assert_eq!(back, pattern);
    sd::write_blocks(&mut h, &card, first, original.as_chunks().0).unwrap();
    sd::read_blocks(&mut h, &card, first, back.as_chunks_mut().0).unwrap();
    assert_eq!(back, original);
    let simulator = h.into_registers();
    assert!(
        simulator
            .written
            .iter()
            .all(|&lba| (2040..2048).contains(&lba))
    );
    assert_eq!(simulator.written.len(), 16);
    assert_eq!(simulator.storage, before);
}

#[test]
fn a_sixteen_bit_queue_is_refused_at_the_door() {
    // A controller whose HCON says 16-bit, over the sim.
    struct Narrow(SimulatedHostController);
    impl crate::host_controller::RegisterWindowAndClock for Narrow {
        fn read(&mut self, o: u32) -> u32 {
            if o == crate::registers::HARDWARE_CONFIGURATION_REGISTER {
                0
            } else {
                self.0.read(o)
            }
        }
        fn write(&mut self, o: u32, v: u32) {
            self.0.write(o, v);
        }
        fn now_microseconds(&mut self) -> u64 {
            self.0.now_microseconds()
        }
    }
    let narrow = Narrow(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        1024,
        32,
    ));
    // The refusal hands the window back untouched: no command went out, and the window brings a
    // card up once it is used as it is.
    let Err(error) = HostController::new(narrow, 50_000_000, None) else {
        panic!("a 16-bit queue was taken");
    };
    assert_eq!(error.width_field(), 0);
    assert_eq!(
        std::format!("{error:?}"),
        "NewControllerError { width_field: 0, .. }"
    );
    assert!(core::error::Error::source(&error).is_none());
    let Narrow(window) = error.into_inner();
    assert!(window.commands.is_empty());
    let Ok((mut h, _)) = HostController::new(window, 50_000_000, None) else {
        panic!("the window was refused a second time");
    };
    assert_eq!(
        sd::identify(&mut h, sd::BusWidth::Four).unwrap().blocks,
        1024
    );
}

/// The refusal names the width field read from `HCON` bits 9 to 7, so a 64-bit queue reports
/// field 2, whatever the other bits of the word hold.
#[test]
fn a_sixty_four_bit_queue_is_refused_with_its_width_field() {
    struct Wide(SimulatedHostController);
    impl crate::host_controller::RegisterWindowAndClock for Wide {
        fn read(&mut self, o: u32) -> u32 {
            if o == crate::registers::HARDWARE_CONFIGURATION_REGISTER {
                // Field 2 (a 64-bit queue) at bits 9 to 7, with bits set on both sides of it.
                0xffff_fc7f | (2 << 7)
            } else {
                self.0.read(o)
            }
        }
        fn write(&mut self, o: u32, v: u32) {
            self.0.write(o, v);
        }
        fn now_microseconds(&mut self) -> u64 {
            self.0.now_microseconds()
        }
    }
    let wide = Wide(SimulatedHostController::new(
        CardKind::SdHighCapacity,
        1024,
        32,
    ));
    let Err(error) = HostController::new(wide, 50_000_000, None) else {
        panic!("a 64-bit queue was taken");
    };
    assert_eq!(error.width_field(), 2);
    assert_eq!(std::format!("{error}"), "unsupported FIFO width field 2");
    let Wide(window) = error.into_inner();
    assert!(window.commands.is_empty());
}

#[test]
fn without_a_tree_depth_the_queue_depth_is_read_from_its_reset_watermark() {
    let (h, _) = HostController::new(
        SimulatedHostController::new(CardKind::SdHighCapacity, 1024, 16),
        50_000_000,
        None,
    )
    .unwrap();
    assert_eq!(h.depth, 16);
}

/// A depth the device tree gives wins over the watermark, and a depth of zero, which no queue
/// has, falls back to the watermark.
#[test]
fn a_tree_depth_wins_over_the_watermark_unless_it_is_zero() {
    let take = |depth| {
        HostController::new(
            SimulatedHostController::new(CardKind::SdHighCapacity, 1024, 16),
            50_000_000,
            depth,
        )
        .unwrap()
        .0
        .depth
    };
    assert_eq!(take(Some(1)), 1);
    assert_eq!(take(Some(64)), 64);
    assert_eq!(take(Some(0)), 16);
}

// **The error paths.** Each test below injects one fault the sim can produce and checks that
// the driver names the step it happened at, because a board transcript that stops is only as
// useful as what its last line says.

use crate::simulator::Fault;

fn faulty(
    kind: CardKind,
    blocks: usize,
    faults: &[(u8, usize, Fault)],
) -> HostController<SimulatedHostController> {
    let mut simulator = SimulatedHostController::new(kind, blocks, 32);
    simulator.faults = faults.to_vec();
    HostController::new(simulator, 50_000_000, Some(32))
        .unwrap()
        .0
}

#[test]
fn an_sd_2_0_standard_capacity_card_answers_the_echo_and_is_still_byte_addressed() {
    let mut h = host(CardKind::SdVersion2, 4096);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    assert_eq!(card.kind, sd::CardKind::SdVersion2);
    assert!(!card.block_addressed);
    // It answered CMD8 but did not set CCS in its OCR, so it is not mistaken for SDHC.
    assert_eq!(card.block_address_argument(2), Some(1024));
}

#[test]
fn a_wrong_interface_echo_is_refused_rather_than_guessed_at() {
    let mut h = faulty(CardKind::SdHighCapacity, 8192, &[(8, 0, Fault::EchoWrong)]);
    assert!(matches!(
        sd::identify(&mut h, sd::BusWidth::Four),
        Err(InitializationError::InterfaceCondition { echo: r }) if r & 0xfff != 0x1aa
    ));
}

/// A simulated controller whose clock moves only when a command is written: `step` microseconds
/// a command, so a test can put a reading exactly on a deadline. A wait that never sees its
/// condition would read this clock forever, so past a million readings it panics instead.
struct CommandClock {
    simulator: SimulatedHostController,
    step: u64,
    now: u64,
    readings: u32,
}

impl crate::host_controller::RegisterWindowAndClock for CommandClock {
    fn read(&mut self, offset: u32) -> u32 {
        self.simulator.read(offset)
    }
    fn write(&mut self, offset: u32, value: u32) {
        if offset == crate::registers::COMMAND_REGISTER {
            self.now += self.step;
        }
        self.simulator.write(offset, value);
    }
    fn now_microseconds(&mut self) -> u64 {
        self.readings += 1;
        assert!(
            self.readings < 1 << 20,
            "a wait read the stopped clock a million times"
        );
        self.now
    }
}

/// Power-up gives up only once a reading is past its one-second deadline: a reading exactly on it
/// still earns one more try. Each try here costs `per_try` commands, so the fifth try's reading
/// lands on the deadline, and a card that answers ready on the sixth is brought up.
#[test]
fn power_up_tries_again_at_a_reading_exactly_on_its_deadline() {
    for (kind, per_try) in [(CardKind::SdHighCapacity, 2), (CardKind::MultimediaCard, 1)] {
        let mut simulator = SimulatedHostController::new(kind, 16_384, 32);
        simulator.busy_polls = 5;
        let clock = CommandClock {
            simulator,
            step: sd::POWER_UP_DEADLINE_MICROSECONDS / (5 * per_try),
            now: 0,
            readings: 0,
        };
        let mut h = HostController::new(clock, 50_000_000, Some(32)).unwrap().0;
        assert!(
            sd::identify(&mut h, sd::BusWidth::Four).is_ok(),
            "{kind:?} gave up on the deadline itself"
        );
    }
}

/// A worker with its own deadline turns a spin into a named failure: a mutant that removes the
/// power-up loop's exit makes this test fail instead of hanging the run.
#[test]
#[cfg_attr(
    miri,
    ignore = "a ten-second wall-clock watchdog; the interpreted spin to the simulated deadline outlasts it"
)]
fn a_card_that_never_finishes_power_up_is_reported_with_its_last_operation_conditions() {
    let (sender, receiver) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        for kind in [CardKind::SdHighCapacity, CardKind::MultimediaCard] {
            let mut simulator = SimulatedHostController::new(kind, 16_384, 32);
            simulator.busy_polls = u32::MAX;
            let mut h = HostController::new(simulator, 50_000_000, Some(32))
                .unwrap()
                .0;
            let busy_done = card::OPERATION_CONDITIONS_BUSY_DONE;
            let reported = matches!(
                sd::identify(&mut h, sd::BusWidth::Four),
                Err(InitializationError::PowerUp { operation_conditions: conditions }) if conditions & busy_done == 0
            );
            let _ = sender.send(reported);
        }
    });
    for _ in 0..2 {
        assert_eq!(
            receiver.recv_timeout(std::time::Duration::from_secs(5)),
            Ok(true),
            "power-up neither finished nor gave up"
        );
    }
}

#[test]
fn an_sd_2_0_card_silent_to_its_first_application_command_is_no_card_not_an_embedded_multimedia_card()
 {
    let mut h = faulty(
        CardKind::SdHighCapacity,
        8192,
        &[(55, 0, Fault::NoResponse)],
    );
    assert!(matches!(
        sd::identify(&mut h, sd::BusWidth::Four),
        Err(InitializationError::NoCard(Error::NoResponse {
            command: 55
        }))
    ));
}

#[test]
fn each_identification_step_names_itself_when_the_card_goes_silent() {
    for index in [2u8, 3, 9, 7] {
        let mut h = faulty(
            CardKind::SdHighCapacity,
            8192,
            &[(index, 0, Fault::NoResponse)],
        );
        assert_eq!(
            sd::identify(&mut h, sd::BusWidth::Four),
            Err(InitializationError::Identify {
                command: index,
                source: Error::NoResponse { command: index }
            }),
            "CMD{index}"
        );
    }
    let mut h = faulty(
        CardKind::MultimediaCard,
        16_384,
        &[(3, 0, Fault::NoResponse)],
    );
    assert_eq!(
        sd::identify(&mut h, sd::BusWidth::Eight),
        Err(InitializationError::Identify {
            command: 3,
            source: Error::NoResponse { command: 3 }
        })
    );
}

#[test]
fn each_configuration_step_names_itself_when_the_card_goes_silent() {
    // ACMD41 takes four CMD55s (three busy polls), so the fifth is ACMD6's.
    for (index, nth) in [(55u8, 4usize), (6, 0), (16, 0)] {
        let mut h = faulty(
            CardKind::SdHighCapacity,
            8192,
            &[(index, nth, Fault::NoResponse)],
        );
        assert_eq!(
            sd::identify(&mut h, sd::BusWidth::Four),
            Err(InitializationError::Configure {
                command: index,
                source: Error::NoResponse { command: index }
            }),
            "CMD{index}"
        );
    }
    // An eMMC's first CMD8 is the interface probe it never answers; its second is EXT_CSD.
    let mut h = faulty(
        CardKind::MultimediaCard,
        16_384,
        &[(8, 1, Fault::NoResponse)],
    );
    assert_eq!(
        sd::identify(&mut h, sd::BusWidth::Eight),
        Err(InitializationError::Configure {
            command: 8,
            source: Error::NoResponse { command: 8 }
        })
    );
}

/// A transfer clock the controller does not take is reported as that, not as the command the
/// step before it sent: two clock updates set the identification clock, and the next two the
/// transfer clock.
#[test]
fn a_transfer_clock_that_is_not_taken_names_the_clock() {
    for (kind, width) in [
        (CardKind::SdHighCapacity, sd::BusWidth::Four),
        (CardKind::MultimediaCard, sd::BusWidth::Eight),
    ] {
        let mut simulator = SimulatedHostController::new(kind, 16_384, 32);
        simulator.clock_updates_taken = Some(2);
        let (mut h, _) = HostController::new(simulator, 50_000_000, None).unwrap();
        assert_eq!(
            sd::identify(&mut h, width),
            Err(InitializationError::TransferClock(Error::ClockUpdate)),
            "{kind:?}"
        );
    }
}

#[test]
fn an_error_bit_in_a_status_answer_stops_identification_at_that_command() {
    let mut h = faulty(
        CardKind::SdHighCapacity,
        8192,
        &[(7, 0, Fault::ErrorStatus)],
    );
    let unknown_error = 1 << 19;
    assert!(matches!(
        sd::identify(&mut h, sd::BusWidth::Four),
        Err(InitializationError::Status { command: 7, card_status: r }) if r & unknown_error != 0
    ));
    let mut h = faulty(
        CardKind::MultimediaCard,
        16_384,
        &[(3, 0, Fault::ErrorStatus)],
    );
    assert!(matches!(
        sd::identify(&mut h, sd::BusWidth::Eight),
        Err(InitializationError::Status { command: 3, .. })
    ));
    let mut h = faulty(
        CardKind::SdHighCapacity,
        8192,
        &[(16, 0, Fault::ErrorStatus)],
    );
    assert!(matches!(
        sd::identify(&mut h, sd::BusWidth::Four),
        Err(InitializationError::Status { command: 16, .. })
    ));
}

#[test]
fn a_card_specific_data_this_driver_cannot_size_is_refused_with_its_structure() {
    let mut simulator = SimulatedHostController::new(CardKind::SdHighCapacity, 8192, 32);
    simulator.zero_capacity = true;
    let mut h = HostController::new(simulator, 50_000_000, Some(32))
        .unwrap()
        .0;
    assert_eq!(
        sd::identify(&mut h, sd::BusWidth::Four),
        Err(InitializationError::Capacity {
            structure_version: 3
        })
    );
}

#[test]
fn a_status_error_on_a_transfer_is_reported_not_swallowed() {
    let mut h = faulty(
        CardKind::SdHighCapacity,
        8192,
        &[(17, 0, Fault::ErrorStatus)],
    );
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    let mut one = [0u8; BLOCK_BYTES];
    assert!(matches!(
        sd::read_blocks(&mut h, &card, 0, one.as_chunks_mut().0),
        Err(BlockTransferError::Status { command: 17, .. })
    ));
    // A single-block write is CMD24; its R1, then the status after programming, are each
    // checked.
    let mut h = faulty(
        CardKind::SdHighCapacity,
        8192,
        &[(24, 0, Fault::ErrorStatus)],
    );
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    assert!(matches!(
        sd::write_blocks(&mut h, &card, 9, one.as_chunks().0),
        Err(BlockTransferError::Status { command: 24, .. })
    ));
    let mut h = faulty(
        CardKind::SdHighCapacity,
        8192,
        &[(13, 0, Fault::ErrorStatus)],
    );
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    assert!(matches!(
        sd::write_blocks(&mut h, &card, 9, one.as_chunks().0),
        Err(BlockTransferError::Status { command: 13, .. })
    ));
    let mut h = host(CardKind::SdHighCapacity, 8192);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    one[0] = 0x77;
    sd::write_blocks(&mut h, &card, 9, one.as_chunks().0).unwrap();
    assert_eq!(h.registers_mut().storage[9][0], 0x77);
    assert_eq!(
        h.registers_mut().commands.iter().rev().nth(1).map(|c| c.0),
        Some(24)
    );
}

#[test]
fn a_card_counting_in_bytes_stops_where_a_32_bit_byte_count_does() {
    let last = (1u64 << 32) / BLOCK_BYTES as u64;
    assert!(sd::can_address_blocks(1 << 40, false, last - 1, 1));
    assert!(!sd::can_address_blocks(1 << 40, false, last, 1));
    assert!(sd::can_address_blocks(1 << 40, true, last, 1));
}

/// Sequential reads in whole 256-block commands walk up from a partition's start, one command
/// per step, and stop where the next would pass the card's end.
#[test]
fn sequential_long_reads_walk_up_from_the_partition_and_stop_at_the_card_end() {
    // Under Miri each 256-block command costs about a minute, so the card is shorter: blocks 16
    // to 1023 fit three 256-block reads and not four.
    let (blocks, reads_that_fit) = if cfg!(miri) { (1024, 3) } else { (2048, 7) };
    let (mut h, _) =
        HostController::new(master_boot_record_card(blocks, 16), 50_000_000, Some(32)).unwrap();
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    let mut buffer = vec![0u8; 256 * BLOCK_BYTES];
    let mut at = 16u64;
    while at + 256 <= card.blocks {
        sd::read_blocks(&mut h, &card, at, buffer.as_chunks_mut().0).unwrap();
        at += 256;
    }
    // Blocks 16 to 2047 fit seven 256-block reads and not eight.
    let reads: Vec<u32> = h
        .into_registers()
        .commands
        .iter()
        .filter(|c| c.0 == 18)
        .map(|c| c.1)
        .collect();
    assert_eq!(
        reads,
        (0..reads_that_fit)
            .map(|k| 16 + 256 * k)
            .collect::<Vec<u32>>()
    );
}

/// An SD card's relative address goes in the high half of every addressed command's argument,
/// the `APP_CMD` before `ACMD6` among them; its CID is decoded with the SD layout and its
/// `ACMD41` argument asks for high capacity only of a card that answered `CMD8`.
#[test]
fn an_sd_card_is_addressed_by_the_relative_card_address_it_chose_and_decoded_as_sd() {
    let mut h = host(CardKind::SdHighCapacity, 8192);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    assert_eq!(
        card.card_id,
        card::CardId {
            manufacturer: 0x1b,
            name: *b"TEST1\0",
            serial: 0x1234_5678,
        }
    );
    let simulator = h.into_registers();
    let set_bus_width_position = simulator.commands.iter().position(|c| c.0 == 6).unwrap();
    assert_eq!(
        simulator.commands[set_bus_width_position - 1],
        (55, 0xb368 << 16)
    );
    assert!(simulator.commands.contains(&(41, 0x4030_0000)));
    let mut h = host(CardKind::SdVersion1, 4096);
    sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    assert!(h.into_registers().commands.contains(&(41, 0x0030_0000)));
}

/// An eMMC of 2 gigabytes or less is byte addressed and sized by its CSD; `EXT_CSD`'s count, which
/// such a part need not fill in, is not trusted for it. A larger one is sized by `EXT_CSD`.
#[test]
fn an_embedded_multimedia_card_is_sized_by_extended_card_specific_data_only_when_it_is_sector_addressed()
 {
    let mut simulator = SimulatedHostController::new(CardKind::MultimediaCard, 4096, 32);
    simulator.multimedia_card_byte_addressed = true;
    simulator.extended_card_specific_data_sectors = Some(99_999);
    let mut h = HostController::new(simulator, 50_000_000, Some(32))
        .unwrap()
        .0;
    let card = sd::identify(&mut h, sd::BusWidth::Eight).unwrap();
    assert!(!card.block_addressed);
    assert_eq!(card.blocks, 4096);
    let mut simulator = SimulatedHostController::new(CardKind::MultimediaCard, 4096, 32);
    simulator.extended_card_specific_data_sectors = Some(99_999);
    let mut h = HostController::new(simulator, 50_000_000, Some(32))
        .unwrap()
        .0;
    let card = sd::identify(&mut h, sd::BusWidth::Eight).unwrap();
    assert!(card.block_addressed);
    assert_eq!(card.blocks, 99_999);
}

/// Identification keeps the `EXT_CSD` bytes its `CMD8` read returned for an eMMC, decoded
/// and raw, so a caller prints them without a second read. The simulator fills no byte but
/// the sector count, so every other field reads zero and the first 32-byte block and the
/// last one are zero blocks. An SD card reports no register, decoded or raw.
#[test]
fn identify_keeps_the_extended_card_specific_data_it_read_for_a_multimedia_card() {
    let mut simulator = SimulatedHostController::new(CardKind::MultimediaCard, 4096, 32);
    simulator.extended_card_specific_data_sectors = Some(99_999);
    let mut h = HostController::new(simulator, 50_000_000, Some(32))
        .unwrap()
        .0;
    let card = sd::identify(&mut h, sd::BusWidth::Eight).unwrap();
    let mut expected = [0u8; BLOCK_BYTES];
    expected[212..216].copy_from_slice(&99_999u32.to_le_bytes());
    let raw = card.extended_card_specific_data_raw().unwrap();
    assert_eq!(raw, &expected);
    assert_eq!(raw[0..32], [0u8; 32]);
    assert_eq!(raw[480..512], [0u8; 32]);
    assert_eq!(raw.chunks(32).count(), 16);
    let decoded = card.extended_card_specific_data().unwrap();
    assert_eq!(
        (
            decoded.sector_count(),
            decoded.revision(),
            decoded.device_type(),
            decoded.bus_width(),
            decoded.high_speed_timing(),
            decoded.partition_configuration(),
            decoded.boot_size_multiplier(),
            decoded.replay_protected_size_multiplier(),
        ),
        (99_999, 0, 0, 0, 0, 0, 0, 0)
    );
    assert_eq!(
        decoded.bus_width_mode(),
        card::ExtendedCardSpecificDataBusWidthMode::OneBit
    );
    let mut h = host(CardKind::SdHighCapacity, 8192);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    assert_eq!(card.extended_card_specific_data(), None);
    assert_eq!(card.extended_card_specific_data_raw(), None);
}

/// The power-up deadline is a comparison past it, not an equality with it: on a clock that
/// steps seven microseconds a read the elapsed time never equals the deadline, as a real
/// clock's need not. A worker with its own deadline turns a spin into a named failure.
#[test]
#[cfg_attr(
    miri,
    ignore = "a ten-second wall-clock watchdog; the interpreted spin to the simulated deadline outlasts it"
)]
fn an_embedded_multimedia_card_that_never_powers_up_is_given_up_on_whatever_the_clock_steps() {
    assert_ne!(sd::POWER_UP_DEADLINE_MICROSECONDS % 7, 0);
    let (sender, receiver) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut simulator = SimulatedHostController::new(CardKind::MultimediaCard, 4096, 32);
        simulator.busy_polls = u32::MAX;
        simulator.clock_step = 7;
        let mut h = HostController::new(simulator, 50_000_000, Some(32))
            .unwrap()
            .0;
        let busy_done = card::OPERATION_CONDITIONS_BUSY_DONE;
        let _ = sender.send(matches!(
            sd::identify(&mut h, sd::BusWidth::Eight),
            Err(InitializationError::PowerUp { operation_conditions: conditions }) if conditions & busy_done == 0
        ));
    });
    assert_eq!(
        receiver.recv_timeout(std::time::Duration::from_secs(10)),
        Ok(true),
        "power-up neither finished nor gave up"
    );
}

/// The SD twin of the test above: `ACMD41` polled for a card that stays busy gives up whatever
/// the clock steps, so the loop's deadline is `>` and never `==`.
#[test]
#[cfg_attr(
    miri,
    ignore = "a ten-second wall-clock watchdog; the interpreted spin to the simulated deadline outlasts it"
)]
fn an_sd_card_that_never_powers_up_is_given_up_on_whatever_the_clock_steps() {
    assert_ne!(sd::POWER_UP_DEADLINE_MICROSECONDS % 7, 0);
    let (sender, receiver) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut simulator = SimulatedHostController::new(CardKind::SdHighCapacity, 4096, 32);
        simulator.busy_polls = u32::MAX;
        simulator.clock_step = 7;
        let mut h = HostController::new(simulator, 50_000_000, Some(32))
            .unwrap()
            .0;
        let busy_done = card::OPERATION_CONDITIONS_BUSY_DONE;
        let _ = sender.send(matches!(
            sd::identify(&mut h, sd::BusWidth::Eight),
            Err(InitializationError::PowerUp { operation_conditions: conditions }) if conditions & busy_done == 0
        ));
    });
    assert_eq!(
        receiver.recv_timeout(std::time::Duration::from_secs(5)),
        Ok(true),
        "power-up neither finished nor gave up"
    );
}

/// Every error enum prints a sentence and is a `core::error::Error`, so a caller can box it or
/// print it with `{}`.
#[test]
fn the_error_enums_display_and_implement_the_error_trait() {
    use crate::host_controller::Error;
    use crate::sd::{BlockTransferError, InitializationError};
    fn text<E: core::error::Error>(e: E) -> std::string::String {
        std::format!("{e}")
    }
    assert_eq!(
        text(Error::BusyBeforeCommand { command: 17 }),
        "the card stayed busy past the deadline before command 17"
    );
    assert_eq!(
        text(InitializationError::GoIdle(Error::NoResponse {
            command: 0
        })),
        "CMD0 failed"
    );
    assert_eq!(
        text(BlockTransferError::Host(Error::ClockUpdate)),
        "the transfer failed"
    );
}

/// **A call that does not match its command's data phase is refused before anything is sent**:
/// `send_command` with a data phase, and `read_data` or `write_data` without one.
#[test]
fn a_call_that_does_not_match_the_commands_data_phase_is_refused_unsent() {
    use crate::command::{self, Command, Data, Response};
    let mut h = host(CardKind::SdHighCapacity, 8192);
    let with_data = Command::with_data(
        command::READ_SINGLE_BLOCK,
        0,
        Response::R1,
        Data::read(BLOCK_BYTES as u32, 1),
    );
    let without_data = Command::new(command::SEND_STATUS, 0, Response::R1);
    let mut buffer = [0u8; BLOCK_BYTES];
    assert_eq!(
        h.send_command(&with_data),
        Err(Error::UnexpectedDataPhase {
            command: command::READ_SINGLE_BLOCK
        })
    );
    assert_eq!(
        h.read_data(&without_data, &mut buffer),
        Err(Error::NoDataPhase {
            command: command::SEND_STATUS
        })
    );
    assert_eq!(
        h.write_data(&without_data, &buffer),
        Err(Error::NoDataPhase {
            command: command::SEND_STATUS
        })
    );
    assert!(h.registers_mut().commands.is_empty());
}

fn text(e: impl core::fmt::Display) -> std::string::String {
    std::format!("{e}")
}

/// **Every reset, clock and command error prints its own sentence**, with its fields where it has
/// them, so a board transcript that stops on one says which and where.
#[test]
fn every_reset_clock_and_command_error_displays_its_sentence() {
    let host_errors = [
        (
            Error::ControlResetStuck { last_read: 0x7 },
            "a control reset bit did not clear (read 0x7)",
        ),
        (
            Error::BusModeResetStuck { last_read: 0x1 },
            "the internal DMA controller's reset bit did not clear (read 0x1)",
        ),
        (
            Error::ClockUpdate,
            "the controller did not take a clock update",
        ),
        (
            Error::CommandNotTaken { command: 17 },
            "command 17 was not taken",
        ),
        (
            Error::CommandTimeout {
                command: 17,
                raw_interrupt_status: 0x100,
            },
            "command 17 timed out (status 0x100)",
        ),
        (
            Error::NoResponse { command: 55 },
            "no card answered command 55",
        ),
        (
            Error::BadResponse {
                command: 2,
                raw_interrupt_status: 0x40,
            },
            "command 2 got a bad response (status 0x40)",
        ),
    ];
    for (error, sentence) in host_errors {
        assert_eq!(text(error), sentence);
    }
}

/// **Every data phase, busy and direct memory access error prints its own sentence**, with its
/// fields, so a board transcript that stops on one says which and where.
#[test]
fn every_data_phase_busy_and_direct_memory_access_error_displays_its_sentence() {
    let host_errors = [
        (
            Error::Data {
                command: 18,
                raw_interrupt_status: 0x80,
            },
            "the data phase of command 18 failed (status 0x80)",
        ),
        (
            Error::DataTimeout {
                command: 18,
                raw_interrupt_status: 0x200,
                bytes_owed: 512,
            },
            "the data phase of command 18 timed out (status 0x200, 512 bytes owed)",
        ),
        (
            Error::UnexpectedDataPhase { command: 13 },
            "command 13 has a data phase",
        ),
        (
            Error::NoDataPhase { command: 13 },
            "command 13 has no data phase",
        ),
        (
            Error::WrongDirection { command: 24 },
            "command 24 moves its data the other way",
        ),
        (
            Error::BufferLength {
                command: 17,
                data_length_bytes: 512,
                buffer_size_bytes: 1024,
            },
            "the data phase of command 17 moves 512 bytes, not 1024",
        ),
        (
            Error::PartialWord {
                command: 17,
                data_length_bytes: 6,
            },
            "the data phase of command 17 moves 6 bytes, not whole words",
        ),
        (
            Error::RegionTooSmall {
                command: 18,
                data_length_bytes: 8704,
                capacity_bytes: 8192,
            },
            "the data phase of command 18 moves 8704 bytes, more than the 8192 the region holds",
        ),
        (
            Error::BusyBeforeCommand { command: 17 },
            "the card stayed busy past the deadline before command 17",
        ),
        (
            Error::BusyAfterCommand { command: 24 },
            "the card stayed busy past the deadline after command 24",
        ),
        (
            Error::DirectMemoryAccess {
                command: 25,
                internal_direct_memory_access_status: 0x4,
            },
            "the internal DMA controller stopped during command 25 (status 0x4)",
        ),
    ];
    for (error, sentence) in host_errors {
        assert_eq!(text(error), sentence);
    }
}

/// **Every refusal of an IDMAC region prints its own sentence**, with the address or size it
/// refused.
#[test]
fn every_region_refusal_displays_its_sentence() {
    use crate::internal_direct_memory_access::NewEngineErrorKind as Refusal;
    let refusals =
        [
            (
                Refusal::NoInternalDirectMemoryAccess { interface_field: 1 },
                "the controller has no internal DMA controller (field 1)",
            ),
            (
                Refusal::SixtyFourBitAddressing,
                "64-bit descriptors are not supported",
            ),
            (
                Refusal::Alignment {
                    direct_memory_access_bus_address:
                        memory_address_kinds::VirtualDeviceAddress::new(0x1001),
                },
                "the region at VirtualDeviceAddress(0x1001) does not start on a page",
            ),
            (
                Refusal::Size { size_bytes: 4096 },
                "a region of 4096 bytes is not a descriptor page and data pages",
            ),
            (
                Refusal::AboveFourGibibytes {
                    direct_memory_access_bus_address:
                        memory_address_kinds::VirtualDeviceAddress::new(0x1_0000_0000),
                },
                "the region at VirtualDeviceAddress(0x100000000) reaches above 4 GiB",
            ),
        ];
    for (refusal, sentence) in refusals {
        assert_eq!(text(refusal), sentence);
    }
}

/// **Every bring-up and block transfer error prints its own sentence**, with the controller error
/// under it where it carries one.
#[test]
fn every_card_error_displays_its_sentence() {
    let initialization_errors = [
        (
            InitializationError::Controller(Error::ControlResetStuck { last_read: 1 }),
            "the controller would not start",
        ),
        (
            InitializationError::GoIdle(Error::NoResponse { command: 0 }),
            "CMD0 failed",
        ),
        (
            InitializationError::InterfaceCondition { echo: 0x1a5 },
            "CMD8 echoed 0x1a5",
        ),
        (
            InitializationError::NoCard(Error::NoResponse { command: 41 }),
            "no memory card answered",
        ),
        (
            InitializationError::PowerUp {
                operation_conditions: 0xff8000,
            },
            "the card stayed busy at power up (OCR 0xff8000)",
        ),
        (
            InitializationError::Identify {
                command: 2,
                source: Error::NoResponse { command: 2 },
            },
            "CMD2 failed during identification",
        ),
        (
            InitializationError::Capacity {
                structure_version: 3,
            },
            "the card specific data gives no capacity (structure 3)",
        ),
        (
            InitializationError::Configure {
                command: 16,
                source: Error::NoResponse { command: 16 },
            },
            "CMD16 failed during configuration",
        ),
        (
            InitializationError::Status {
                command: 7,
                card_status: 0x80000,
            },
            "CMD7 reported a card error (status 0x80000)",
        ),
        (
            InitializationError::TransferClock(Error::ClockUpdate),
            "the transfer clock would not start",
        ),
    ];
    for (error, sentence) in initialization_errors {
        assert_eq!(text(error), sentence);
    }
    let block_transfer_errors = [
        (BlockTransferError::NoBlocks, "the buffer holds no block"),
        (
            BlockTransferError::TooManyBlocks { blocks: 8_388_608 },
            "8388608 blocks are more than the 8388607 one command moves",
        ),
        (
            BlockTransferError::OutOfRange {
                logical_block_address: 8192,
                blocks: 2,
            },
            "the range of 2 blocks from block 8192 runs past the card's last block",
        ),
        (
            BlockTransferError::OutOfRange {
                logical_block_address: 8192,
                blocks: 1,
            },
            "the range of 1 block from block 8192 runs past the card's last block",
        ),
        (
            BlockTransferError::PastCommandArgument {
                logical_block_address: 8_388_608,
                blocks: 3,
            },
            "the range of 3 blocks from block 8388608 runs past what a 32-bit command argument reaches",
        ),
        (
            BlockTransferError::Host(Error::BusyAfterCommand { command: 24 }),
            "the transfer failed",
        ),
        (
            BlockTransferError::Status {
                command: 18,
                card_status: 0x400000,
            },
            "CMD18 reported a card error (status 0x400000)",
        ),
    ];
    for (error, sentence) in block_transfer_errors {
        assert_eq!(text(error), sentence);
    }
}

/// **A wrapping error hands its controller error to `source`**, and an error that wraps nothing
/// has no source, so a report that walks the chain prints each cause once.
#[test]
fn a_wrapping_error_returns_its_controller_error_from_source() {
    use core::error::Error as _;
    let inner = Error::NoResponse { command: 2 };
    let wrapping = [
        InitializationError::Controller(inner),
        InitializationError::GoIdle(inner),
        InitializationError::NoCard(inner),
        InitializationError::Identify {
            command: 2,
            source: inner,
        },
        InitializationError::Configure {
            command: 2,
            source: inner,
        },
        InitializationError::TransferClock(inner),
    ];
    for error in wrapping {
        let source = error.source().expect("a wrapping error has a source");
        assert_eq!(source.downcast_ref::<Error>(), Some(&inner), "{error:?}");
    }
    assert!(
        InitializationError::Capacity {
            structure_version: 3
        }
        .source()
        .is_none()
    );
    let host = BlockTransferError::Host(inner);
    let source = host.source().expect("a host error has a source");
    assert_eq!(source.downcast_ref::<Error>(), Some(&inner));
    assert!(BlockTransferError::NoBlocks.source().is_none());
    assert!(
        BlockTransferError::OutOfRange {
            logical_block_address: 0,
            blocks: 1
        }
        .source()
        .is_none()
    );
    assert!(Error::BusyAfterCommand { command: 24 }.source().is_none());
}

/// A card still busy when a transfer is due is reported before the command, which is not sent;
/// a card that never finishes programming a write is reported after the command that wrote.
#[test]
fn a_busy_card_is_reported_before_or_after_the_command_it_holds_up() {
    use crate::host_controller::Error;
    let mut h = host(CardKind::SdHighCapacity, 8192);
    let card = sd::identify(&mut h, sd::BusWidth::Four).unwrap();
    h.registers_mut().clock_step = 1_000;
    h.registers_mut().programming_never_ends = true;
    let one = [[0u8; BLOCK_BYTES]; 1];
    assert_eq!(
        sd::write_blocks(&mut h, &card, 9, &one),
        Err(BlockTransferError::Host(Error::BusyAfterCommand {
            command: 24
        }))
    );
    h.registers_mut().busy_forever = true;
    let mut two = [[0u8; BLOCK_BYTES]; 2];
    assert_eq!(
        sd::read_blocks(&mut h, &card, 0, &mut two),
        Err(BlockTransferError::Host(Error::BusyBeforeCommand {
            command: 18
        }))
    );
}
