use super::*;
use crate::{
    dwc3::xhci::tests::host,
    usb::{
        Speed,
        control::{
            GET_DESCRIPTOR, SET_ADDRESS, SET_CONFIGURATION,
            tests::{setup, transfer},
        },
        hub::{Hub, Ports},
    },
};
use stela_drivers::{audio::Direction, usb::audio::Sync as StreamSync};

fn configured() -> Audio {
    let mut a = Audio::new();
    transfer(&mut a, setup(0, SET_ADDRESS, 4, 0, 0), &[]).unwrap();
    transfer(&mut a, setup(0, SET_CONFIGURATION, 1, 0, 0), &[]).unwrap();
    a
}

/// A class request to entity `entity` of the control interface.
fn entity(request_type: u8, request: u8, selector: u8, entity: u8, length: u16) -> [u8; 8] {
    setup(
        request_type,
        request,
        u16::from(selector) << 8,
        u16::from(entity) << 8,
        length,
    )
}

fn stream(a: &mut Audio, alternate: u16) {
    transfer(a, setup(0x01, SET_INTERFACE, alternate, 1, 0), &[]).unwrap();
}

#[test]
fn descriptors_describe_one_stereo_uac2_output_without_capture() {
    let mut a = configured();
    let config = transfer(&mut a, setup(0x80, GET_DESCRIPTOR, 0x200, 0, 512), &[]).unwrap();
    assert_eq!(
        usize::from(u16::from_le_bytes([config[2], config[3]])),
        config.len()
    );
    assert_eq!(config[4], 2, "control and streaming interfaces");
    // Every descriptor's length walks the configuration exactly.
    let mut at = 0;
    let mut terminals = Vec::new();
    while at < config.len() {
        let d = &config[at..at + usize::from(config[at])];
        if d[1] == INTERFACE && d[2] == 1 {
            // The streaming interface: its subtypes mean other things.
            break;
        }
        if d[1] == CS_INTERFACE && matches!(d[2], INPUT_TERMINAL | OUTPUT_TERMINAL) && d.len() >= 6
        {
            terminals.push((d[2], u16::from_le_bytes([d[4], d[5]])));
        }
        at += d.len();
    }
    let mut rest = at;
    while rest < config.len() {
        rest += usize::from(config[rest]);
    }
    assert_eq!(rest, config.len());
    // USB streaming in, speaker out: no microphone or line input.
    assert_eq!(
        terminals,
        [(INPUT_TERMINAL, 0x0101), (OUTPUT_TERMINAL, 0x0301)]
    );
    let other = transfer(&mut a, setup(0x80, GET_DESCRIPTOR, 0x700, 0, 512), &[]).unwrap();
    assert_eq!(other.len(), config.len());
}

#[test]
fn clock_and_feature_unit_requests_answer_as_uac2_defines() {
    let mut a = configured();
    assert_eq!(
        transfer(&mut a, entity(0xa1, CUR, SAM_FREQ, CLOCK, 4), &[]).unwrap(),
        48_000u32.to_le_bytes()
    );
    // A host reads the subrange count first, then the whole block.
    assert_eq!(
        transfer(&mut a, entity(0xa1, RANGE, SAM_FREQ, CLOCK, 2), &[]).unwrap(),
        [1, 0]
    );
    let block = transfer(&mut a, entity(0xa1, RANGE, SAM_FREQ, CLOCK, 14), &[]).unwrap();
    assert_eq!(&block[2..6], 48_000u32.to_le_bytes());
    assert_eq!(&block[6..10], 48_000u32.to_le_bytes());
    assert_eq!(
        transfer(&mut a, entity(0xa1, CUR, CLOCK_VALID, CLOCK, 1), &[]).unwrap(),
        [1]
    );
    transfer(
        &mut a,
        entity(0x21, CUR, SAM_FREQ, CLOCK, 4),
        &48_000u32.to_le_bytes(),
    )
    .unwrap();
    assert!(
        transfer(
            &mut a,
            entity(0x21, CUR, SAM_FREQ, CLOCK, 4),
            &44_100u32.to_le_bytes()
        )
        .is_err()
    );
    // Volume: range, clamping and rounding toward the minimum.
    assert_eq!(
        transfer(&mut a, entity(0xa1, RANGE, VOLUME, FEATURE, 8), &[]).unwrap(),
        [1, 0, 0x00, 0xc4, 0, 0, 0x80, 0]
    );
    for (asked, kept) in [
        (-6 * 256, -6 * 256),
        (-77, -128),
        (100, 0),
        (-30_000, -60 * 256),
    ] {
        transfer(
            &mut a,
            entity(0x21, CUR, VOLUME, FEATURE, 2),
            &i16::to_le_bytes(asked),
        )
        .unwrap();
        assert_eq!(
            transfer(&mut a, entity(0xa1, CUR, VOLUME, FEATURE, 2), &[]).unwrap(),
            i16::to_le_bytes(kept)
        );
    }
    transfer(&mut a, entity(0x21, CUR, MUTE, FEATURE, 1), &[1]).unwrap();
    assert_eq!(
        transfer(&mut a, entity(0xa1, CUR, MUTE, FEATURE, 1), &[]).unwrap(),
        [1]
    );
    // Per-channel controls, unknown entities and selectors STALL.
    assert!(transfer(&mut a, setup(0xa1, CUR, 0x0201, 0x0300, 2), &[]).is_err());
    assert!(transfer(&mut a, entity(0xa1, CUR, VOLUME, 9, 2), &[]).is_err());
    assert!(transfer(&mut a, entity(0xa1, CUR, 7, FEATURE, 2), &[]).is_err());
}

#[test]
fn streamed_samples_reach_the_ring_msb_aligned_with_gain_applied() {
    let mut a = configured();
    // No setting selected: the endpoint does not exist.
    assert_eq!(a.packet(STREAM, Token::Out, &mut [0; 4]), Ok(Reply::Stall));
    stream(&mut a, 1);
    assert!(a.streaming());
    let mut packet = [0x34, 0x12, 0xcc, 0xed, 0xff, 0x7f, 0x00, 0x80];
    assert_eq!(a.packet(STREAM, Token::Out, &mut packet), Ok(Reply::Ack(8)));
    let mut out = [[0; 2]; 4];
    assert_eq!(a.take(&mut out), 2);
    assert_eq!(out[0], [0x1234_0000, 0xedcc_0000u32 as i32]);
    assert_eq!(out[1], [0x7fff_0000, i32::MIN]);
    stream(&mut a, 2);
    let mut packet = [0x56, 0x34, 0x12, 0x00, 0x00, 0x80, 0xff];
    a.packet(STREAM, Token::Out, &mut packet).unwrap();
    assert_eq!(a.take(&mut out), 1);
    assert_eq!(out[0], [0x1234_5600, i32::MIN]);
    assert_eq!(a.status().counters.split, 1);
    // -6 dB halves the amplitude to within the step table's rounding.
    transfer(
        &mut a,
        entity(0x21, CUR, VOLUME, FEATURE, 2),
        &i16::to_le_bytes(-6 * 256),
    )
    .unwrap();
    let mut packet = [0, 0, 0x40, 0, 0, 0x40];
    a.packet(STREAM, Token::Out, &mut packet).unwrap();
    a.take(&mut out);
    let half = f64::from(out[0][0]) / f64::from(0x4000_0000);
    assert!((half - 0.501).abs() < 0.001, "{half}");
    transfer(&mut a, entity(0x21, CUR, MUTE, FEATURE, 1), &[1]).unwrap();
    a.packet(STREAM, Token::Out, &mut packet).unwrap();
    a.take(&mut out);
    assert_eq!(out[0], [0, 0]);
}

#[test]
fn a_full_ring_drops_its_oldest_frames_and_asks_for_service() {
    let mut a = configured();
    stream(&mut a, 1);
    let mut first = true;
    // 300 ms of 1 ms packets, frame n carrying n.
    for packet in 0..300u32 {
        let mut bytes = Vec::new();
        for n in packet * 48..packet * 48 + 48 {
            bytes.extend_from_slice(&(n as u16).to_le_bytes());
            bytes.extend_from_slice(&(n as u16).to_le_bytes());
        }
        a.packet(STREAM, Token::Out, &mut bytes).unwrap();
        if first {
            // One 1 ms packet is under the 5 ms that asks for service.
            assert!(!a.take_due());
            first = false;
        }
    }
    assert!(a.take_due());
    assert!(!a.take_due());
    assert_eq!(a.queued(), RING_FRAMES);
    let status = a.status();
    assert_eq!(status.counters.received, 300 * 48);
    assert_eq!(status.counters.overflowed, (300 * 48 - RING_FRAMES) as u64);
    let mut out = [[0; 2]; 1];
    a.take(&mut out);
    let oldest = (300 * 48 - RING_FRAMES) as u16;
    assert_eq!(out[0][0], i32::from(oldest as i16) << 16);
    // Leaving the setting keeps what is queued; reconfiguring drops it.
    stream(&mut a, 0);
    assert!(!a.streaming());
    assert_eq!(a.queued(), RING_FRAMES - 1);
    transfer(&mut a, setup(0, SET_CONFIGURATION, 1, 0, 0), &[]).unwrap();
    assert_eq!(a.queued(), 0);
}

struct One(Audio);
impl Ports for One {
    fn count(&self) -> usize {
        1
    }
    fn speed(&self, _: usize) -> Speed {
        Speed::High
    }
    fn function(&mut self, _: usize) -> &mut dyn Function {
        &mut self.0
    }
    fn function_ref(&self, _: usize) -> &dyn Function {
        &self.0
    }
}

/// The host's own UAC2 class driver binds the function behind the native
/// hub on the modeled xHCI and plays PCM through its isochronous endpoint:
/// the descriptors, the class requests and the isochronous OUT path.
#[test]
fn a_uac2_host_driver_plays_through_the_isochronous_endpoint() {
    let hub = Hub::new(One(Audio::new()), "HUB").unwrap();
    let mut bench = host::bench(hub);
    let mut found = host::run(&mut bench);
    assert!(found.failures.is_empty(), "{:?}", found.failures);
    assert_eq!(found.audio.len(), 1, "{:?}", found.unused);
    let mut audio = found.audio.remove(0);
    let formats: Vec<_> = audio
        .binding()
        .formats
        .iter()
        .map(|f| (f.direction, f.channels, f.subslot, f.bits, f.sync.clone()))
        .collect();
    assert_eq!(
        formats,
        [
            (Direction::Playback, 2, 2, 16, StreamSync::Adaptive),
            (Direction::Playback, 2, 3, 24, StreamSync::Adaptive),
        ]
    );
    for (index, subslot) in [(1usize, 3usize), (0, 2)] {
        // 100 ms of a ramp, each sample's subslot bytes distinct.
        let frames = 4800usize;
        let mut pcm = Vec::new();
        for n in 0..frames * 2 {
            let value = (n as u32).wrapping_mul(2_654_435_761);
            pcm.extend_from_slice(&value.to_le_bytes()[..subslot]);
        }
        audio.start_playback(index, RATE, &pcm, true).unwrap();
        let mut drained = false;
        for _ in 0..20_000 {
            if audio.poll().unwrap().playback_drained {
                drained = true;
                break;
            }
        }
        assert!(drained, "{:?}", audio.progress());
        let model = &mut bench.model.borrow_mut().function.ports.0;
        // A finite stream ends by selecting the zero-bandwidth setting.
        assert!(!model.streaming());
        let mut out = vec![[0i32; 2]; frames + 1];
        assert_eq!(model.take(&mut out), frames);
        for (n, frame) in out[..frames].iter().enumerate() {
            for (c, sample) in frame.iter().enumerate() {
                let value = ((n * 2 + c) as u32).wrapping_mul(2_654_435_761);
                let mut word = [0u8; 4];
                word[4 - subslot..].copy_from_slice(&value.to_le_bytes()[..subslot]);
                assert_eq!(*sample, i32::from_le_bytes(word), "frame {n}");
            }
        }
        assert_eq!(model.status().counters.overflowed, 0);
    }
    // The host's mute and volume reach the feature unit.
    audio.set_mute(FEATURE, 0, true).unwrap();
    audio.set_volume(FEATURE, 0, -12 * 256).unwrap();
    let status = bench.model.borrow().function.ports.0.status();
    assert!(status.muted);
    assert_eq!(status.volume, -12 * 256);
}

fn configured_duplex() -> Audio {
    let mut a = Audio::duplex();
    transfer(&mut a, setup(0, SET_ADDRESS, 4, 0, 0), &[]).unwrap();
    transfer(&mut a, setup(0, SET_CONFIGURATION, 1, 0, 0), &[]).unwrap();
    a
}

fn capture_stream(a: &mut Audio, alternate: u16) {
    transfer(a, setup(0x01, SET_INTERFACE, alternate, 2, 0), &[]).unwrap();
}

#[test]
fn duplex_descriptors_declare_speaker_and_microphone() {
    let mut a = configured_duplex();
    let config = transfer(&mut a, setup(0x80, GET_DESCRIPTOR, 0x200, 0, 512), &[]).unwrap();
    assert_eq!(
        usize::from(u16::from_le_bytes([config[2], config[3]])),
        config.len()
    );
    assert_eq!(config[4], 3, "control, playback, and capture interfaces");
    let mut at = 0;
    let mut terminals = Vec::new();
    while at < config.len() {
        let d = &config[at..at + usize::from(config[at])];
        if d[1] == INTERFACE && d[2] == 1 {
            break;
        }
        if d[1] == CS_INTERFACE && matches!(d[2], INPUT_TERMINAL | OUTPUT_TERMINAL) && d.len() >= 6
        {
            terminals.push((d[2], d[3], u16::from_le_bytes([d[4], d[5]])));
        }
        at += d.len();
    }
    let mut rest = at;
    while rest < config.len() {
        rest += usize::from(config[rest]);
    }
    assert_eq!(rest, config.len());
    assert_eq!(
        terminals,
        [
            (INPUT_TERMINAL, INPUT, 0x0101),
            (OUTPUT_TERMINAL, OUTPUT, 0x0301),
            (INPUT_TERMINAL, CAPTURE_INPUT, 0x0201),
            (OUTPUT_TERMINAL, CAPTURE_OUTPUT, 0x0101),
        ]
    );
    let other = transfer(&mut a, setup(0x80, GET_DESCRIPTOR, 0x700, 0, 512), &[]).unwrap();
    assert_eq!(other.len(), config.len());
}

#[test]
fn duplex_capture_interface_feature_unit_and_in_streaming() {
    let mut a = configured_duplex();
    assert!(!a.capture_streaming());
    assert_eq!(a.capture_room(), RING_FRAMES);
    assert_eq!(
        a.packet(STREAM_IN, Token::In, &mut [0u8; 256]),
        Ok(Reply::Stall)
    );

    // Interface 2 alternate switching and GET_INTERFACE.
    capture_stream(&mut a, 1);
    assert!(a.capture_streaming());
    assert_eq!(
        transfer(&mut a, setup(0x81, GET_INTERFACE, 0, 2, 1), &[]).unwrap(),
        [1]
    );
    assert_eq!(a.capture_status().alternate, 1);
    assert_eq!(a.capture_status().bits, 16);

    // Deliver two 16-bit-aligned frames; remaining 46 of 48 frames zero-pad.
    let sent = a.deliver_capture(&[
        [0x1234_0000, 0xedcc_0000u32 as i32],
        [0x7fff_0000, i32::MIN],
    ]);
    assert_eq!(sent, 2);
    assert_eq!(a.capture_room(), RING_FRAMES - 2);

    let mut packet = [0xa5u8; 196];
    assert_eq!(
        a.packet(STREAM_IN, Token::In, &mut packet),
        Ok(Reply::Ack(48 * 4))
    );
    assert_eq!(
        &packet[..8],
        &[0x34, 0x12, 0xcc, 0xed, 0xff, 0x7f, 0x00, 0x80]
    );
    assert!(packet[8..48 * 4].iter().all(|&b| b == 0));
    assert_eq!(a.capture_status().counters.sent, 48);
    assert_eq!(a.capture_status().counters.underruns, 46);

    // Switch to 24-bit capture (alt 2), test gain (-6 dB) and mute on CAPTURE_FEATURE (ID 6).
    capture_stream(&mut a, 2);
    assert_eq!(a.capture_status().alternate, 2);
    assert_eq!(a.capture_status().bits, 24);
    assert_eq!(
        transfer(&mut a, entity(0xa1, RANGE, VOLUME, CAPTURE_FEATURE, 8), &[]).unwrap(),
        [1, 0, 0x00, 0xc4, 0, 0, 0x80, 0]
    );
    a.deliver_capture(&[[0x1234_5600, i32::MIN]]);
    let mut packet24 = [0u8; 294];
    assert_eq!(
        a.packet(STREAM_IN, Token::In, &mut packet24),
        Ok(Reply::Ack(48 * 6))
    );
    assert_eq!(&packet24[..6], &[0x56, 0x34, 0x12, 0x00, 0x00, 0x80]);

    transfer(
        &mut a,
        entity(0x21, CUR, VOLUME, CAPTURE_FEATURE, 2),
        &i16::to_le_bytes(-6 * 256),
    )
    .unwrap();
    assert_eq!(
        transfer(&mut a, entity(0xa1, CUR, VOLUME, CAPTURE_FEATURE, 2), &[]).unwrap(),
        i16::to_le_bytes(-6 * 256)
    );
    assert_eq!(a.capture_status().volume, -6 * 256);
    a.deliver_capture(&[[0x4000_0000, 0x4000_0000]]);
    a.packet(STREAM_IN, Token::In, &mut packet24).unwrap();
    let sample = i32::from_le_bytes([0, packet24[0], packet24[1], packet24[2]]);
    let half = f64::from(sample) / f64::from(0x4000_0000);
    assert!((half - 0.501).abs() < 0.001, "{half}");

    transfer(&mut a, entity(0x21, CUR, MUTE, CAPTURE_FEATURE, 1), &[1]).unwrap();
    assert!(a.capture_status().muted);
    a.deliver_capture(&[[0x4000_0000, 0x4000_0000]]);
    a.packet(STREAM_IN, Token::In, &mut packet24).unwrap();
    assert_eq!(&packet24[..6], &[0; 6]);

    // Speaker-only Audio::new() rejects Interface 2 and CAPTURE_FEATURE.
    let mut speaker = configured();
    assert!(transfer(&mut speaker, setup(0x01, SET_INTERFACE, 1, 2, 0), &[]).is_err());
    assert!(transfer(&mut speaker, entity(0xa1, CUR, MUTE, CAPTURE_FEATURE, 1), &[]).is_err());
    assert_eq!(speaker.capture_room(), 0);
    assert_eq!(speaker.deliver_capture(&[[0x1000_0000, 0x1000_0000]]), 0);
}

#[test]
fn a_uac2_host_driver_captures_and_plays_on_duplex_audio() {
    let hub = Hub::new(One(Audio::duplex()), "HUB").unwrap();
    let mut bench = host::bench(hub);
    let mut found = host::run(&mut bench);
    assert!(found.failures.is_empty(), "{:?}", found.failures);
    assert_eq!(found.audio.len(), 1, "{:?}", found.unused);
    let mut audio = found.audio.remove(0);
    let formats: Vec<_> = audio
        .binding()
        .formats
        .iter()
        .map(|f| (f.direction, f.channels, f.subslot, f.bits, f.sync.clone()))
        .collect();
    assert_eq!(
        formats,
        [
            (Direction::Playback, 2, 2, 16, StreamSync::Adaptive),
            (Direction::Playback, 2, 3, 24, StreamSync::Adaptive),
            (Direction::Capture, 2, 2, 16, StreamSync::Synchronous),
            (Direction::Capture, 2, 3, 24, StreamSync::Synchronous),
        ]
    );

    // Pre-fill 96 frames (2 ms) of distinct stereo samples in the capture ring.
    let frames: Vec<[i32; 2]> = (0..96i32)
        .map(|n| [(n + 1) << 16, -(n + 1) << 16])
        .collect();
    assert_eq!(
        bench.model.borrow_mut().function.ports.0.deliver_capture(&frames),
        96
    );
    audio.start_capture(2, RATE).unwrap();
    assert!(bench.model.borrow().function.ports.0.capture_streaming());
    let mut captured = vec![0u8; 96 * 4];
    let mut filled = 0usize;
    for _ in 0..20_000 {
        audio.poll().unwrap();
        let n = audio.read_capture(&mut captured[filled..]).unwrap();
        filled += n;
        if filled == captured.len() {
            break;
        }
    }
    assert_eq!(filled, captured.len());
    for (n, chunk) in captured.as_chunks::<4>().0.iter().enumerate() {
        let left = i16::from_le_bytes([chunk[0], chunk[1]]);
        let right = i16::from_le_bytes([chunk[2], chunk[3]]);
        assert_eq!(left, (n + 1) as i16);
        assert_eq!(right, -((n + 1) as i16));
    }
    audio.stop_capture().unwrap();
    assert!(!bench.model.borrow().function.ports.0.capture_streaming());

    // Capture feature unit controls reach ID 6 independently of speaker ID 3.
    audio.set_mute(CAPTURE_FEATURE, 0, true).unwrap();
    audio.set_volume(CAPTURE_FEATURE, 0, -9 * 256).unwrap();
    let model = bench.model.borrow();
    assert!(!model.function.ports.0.status().muted);
    let cap = model.function.ports.0.capture_status();
    assert!(cap.muted);
    assert_eq!(cap.volume, -9 * 256);
}
