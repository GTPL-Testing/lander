//! Keeps `web/src/protocol.ts` honest about the test-stand messages.
//!
//! This test serializes one of every stand message, command and enum variant with serde_json
//! (exactly what the bridge sends over the WebSocket) and renders them as a TypeScript file,
//! `web/src/protocol.parity.ts`, whose values are annotated with the hand-written TS types.
//! `npm run build` type-checks that file, so a field renamed, added or retyped on either side
//! fails one of the two builds:
//!
//! - Rust changed: this test fails because the generated file differs. Regenerate with
//!   `UPDATE_PARITY=1 cargo test -p gs-bridge --test stand_protocol_parity`, then
//!   `npm run build` in `web/` says whether protocol.ts still agrees.
//! - protocol.ts changed: `npm run build` fails on protocol.parity.ts.
//!
//! The variant lists are built from exhaustive matches, so adding an enum variant in Rust
//! does not compile until it is listed here.

use gs_protocol::*;
use std::path::PathBuf;

fn channel_name(c: StandChannel) -> &'static str {
    match c {
        StandChannel::Opt => "Opt",
        StandChannel::Ipt => "Ipt",
        StandChannel::Ept => "Ept",
        StandChannel::M1 => "M1",
        StandChannel::M2 => "M2",
        StandChannel::Pupt => "Pupt",
        StandChannel::Lfpt => "Lfpt",
        StandChannel::T1 => "T1",
        StandChannel::T2 => "T2",
        StandChannel::Thrust => "Thrust",
        StandChannel::NitrousMass => "NitrousMass",
        StandChannel::RcsThrust => "RcsThrust",
    }
}

fn all_channels() -> Vec<StandChannel> {
    use StandChannel::*;
    let all = vec![Opt, Ipt, Ept, M1, M2, Pupt, Lfpt, T1, T2, Thrust, NitrousMass, RcsThrust];
    for c in &all {
        channel_name(*c); // exhaustive: a new variant fails to compile above
    }
    all
}

fn all_valves() -> Vec<ValveId> {
    use ValveId::*;
    let all = vec![
        Omv, Mtv, IgV, OFill, OIso, OVnt, PuMv, PuFill, PuIso, PuVnt, PuMvnt, LfVnt, TVnt, Rcs1,
        Rcs2,
    ];
    for v in &all {
        match v {
            Omv | Mtv | IgV | OFill | OIso | OVnt | PuMv | PuFill | PuIso | PuVnt | PuMvnt
            | LfVnt | TVnt | Rcs1 | Rcs2 => {}
        }
    }
    all
}

fn all_outputs() -> Vec<StandOutput> {
    let all = vec![StandOutput::Igniter, StandOutput::DaqSync];
    for o in &all {
        match o {
            StandOutput::Igniter | StandOutput::DaqSync => {}
        }
    }
    all
}

fn all_stand_commands() -> Vec<StandCommand> {
    let all = vec![
        StandCommand::Arm,
        StandCommand::Disarm,
        StandCommand::Abort,
        StandCommand::SetMtvPercent(42.5),
        StandCommand::SetOutput { id: StandOutput::Igniter, on: true },
        StandCommand::StartSequence("hotfire".into()),
    ];
    for c in &all {
        match c {
            StandCommand::Arm
            | StandCommand::Disarm
            | StandCommand::Abort
            | StandCommand::SetMtvPercent(_)
            | StandCommand::SetOutput { .. }
            | StandCommand::StartSequence(_) => {}
        }
    }
    all
}

fn json<T: serde::Serialize>(v: &T) -> String {
    serde_json::to_string_pretty(v).unwrap()
}

fn render() -> String {
    let valves: Vec<ValveStatus> = all_valves()
        .into_iter()
        .enumerate()
        .map(|(i, id)| ValveStatus {
            id,
            state: [ValveState::Closed, ValveState::Open, ValveState::Unknown][i % 3],
            position_deg: (id == ValveId::Mtv).then_some(45.0),
        })
        .collect();
    let telemetry = StandTelemetry {
        time_s: 12.5,
        source: Source::Stand,
        channels: all_channels().into_iter().map(|c| (c, 1.5)).collect(),
        valves,
        outputs_on: all_outputs(),
        mtv_percent: Some(50.0),
    };
    let status_running = StandStatus {
        time_s: 3.0,
        mode: StandMode::Sequence,
        actuation_link_ok: true,
        loadcell_link_ok: false,
        sequences: vec!["coldflow".into(), "hotfire".into()],
        sequence: Some(SequenceProgress {
            name: "hotfire".into(),
            t_s: 1.25,
            duration_s: 70.0,
            next_step: Some((3, "T+2.0 omv open".into())),
            steps_total: 12,
        }),
    };
    let status_idle: Vec<StandStatus> = [StandMode::Safe, StandMode::Armed]
        .into_iter()
        .map(|mode| StandStatus {
            mode,
            sequence: None,
            ..status_running.clone()
        })
        .collect();
    let events: Vec<EventMsg> = [Severity::Info, Severity::Warning, Severity::Critical]
        .into_iter()
        .map(|severity| EventMsg { time_s: 1.0, severity, text: "x".into() })
        .collect();
    let acks = vec![
        CommandAck { seq: 1, time_s: 1.0, result: AckResult::Accepted },
        CommandAck { seq: 2, time_s: 1.0, result: AckResult::Rejected("stand not armed".into()) },
    ];
    let mut commands: Vec<CommandKind> =
        all_stand_commands().into_iter().map(CommandKind::Stand).collect();
    commands.push(CommandKind::SetValve { id: ValveId::PuIso, open: false });
    let channels: Vec<&str> = all_channels().into_iter().map(channel_name).collect();
    let valve_ids: Vec<String> = all_valves()
        .iter()
        .map(|v| serde_json::to_value(v).unwrap().as_str().unwrap().to_string())
        .collect();

    format!(
        "// GENERATED by crates/gs-bridge/tests/stand_protocol_parity.rs. Do not edit.\n\
         // Regenerate: UPDATE_PARITY=1 cargo test -p gs-bridge --test stand_protocol_parity\n\
         // These are the bridge's real JSON for the stand messages; tsc checks them against\n\
         // the hand-written types in protocol.ts.\n\
         import type {{ CommandAck, CommandKind, EventMsg, StandChannel, StandStatus, StandTelemetry, ValveId }} from \"./protocol\";\n\
         import {{ STAND_CHANNELS, VALVE_IDS }} from \"./protocol\";\n\
         \n\
         export const PARITY_STAND_TELEMETRY: StandTelemetry = {telemetry};\n\
         export const PARITY_STAND_STATUS: StandStatus[] = {status};\n\
         export const PARITY_EVENTS: EventMsg[] = {events};\n\
         export const PARITY_ACKS: CommandAck[] = {acks};\n\
         export const PARITY_COMMANDS: CommandKind[] = {commands};\n\
         \n\
         // Every Rust variant is a TS one, and every TS one is a Rust one.\n\
         const RUST_CHANNELS = {channels} as const satisfies readonly StandChannel[];\n\
         const RUST_VALVE_IDS = {valve_ids} as const satisfies readonly ValveId[];\n\
         type Same<A, B> = [A] extends [B] ? ([B] extends [A] ? true : false) : false;\n\
         export const PARITY_CHANNELS_MATCH: Same<(typeof STAND_CHANNELS)[number], (typeof RUST_CHANNELS)[number]> = true;\n\
         export const PARITY_VALVES_MATCH: Same<(typeof VALVE_IDS)[number], (typeof RUST_VALVE_IDS)[number]> = true;\n",
        telemetry = json(&telemetry),
        status = json(&{
            let mut v = status_idle;
            v.push(status_running);
            v
        }),
        events = json(&events),
        acks = json(&acks),
        commands = json(&commands),
        channels = json(&channels),
        valve_ids = json(&valve_ids),
    )
}

#[test]
fn web_protocol_matches_stand_json() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../web/src/protocol.parity.ts");
    let want = render();
    if std::env::var_os("UPDATE_PARITY").is_some() {
        std::fs::write(&path, &want).unwrap();
        return;
    }
    let have = std::fs::read_to_string(&path).unwrap_or_default();
    assert!(
        have == want,
        "{} is out of date with gs-protocol. Regenerate it with\n  \
         UPDATE_PARITY=1 cargo test -p gs-bridge --test stand_protocol_parity\n\
         then run `npm run build` in web/ to see whether protocol.ts still matches.",
        path.display()
    );
}
