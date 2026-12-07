//! Runtime behaviour against real compiled programs.
//! Needs `mise run programs` first (the `test` task does that).

use locust_core::*;
use std::collections::BTreeMap;

fn wasm(name: &str) -> Vec<u8> {
    let path = format!("{}/../../programs/target/wasm32v1-none/release/{name}.wasm", env!("CARGO_MANIFEST_DIR"));
    std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}; run `mise run programs`"))
}

fn modules(names: &[&str]) -> BTreeMap<String, Vec<u8>> {
    names.iter().map(|n| (format!("{n}.wasm"), wasm(n))).collect()
}

fn latest(name: &str, size: u32) -> TopicSpec {
    TopicSpec { name: name.into(), size, kind: TopicKind::Latest }
}

fn program(name: &str, budget: u64) -> ProgramSpec {
    ProgramSpec {
        name: name.into(),
        module: format!("{name}.wasm"),
        period_ticks: 1,
        phase: 0,
        budget,
        memory_bytes: 128 * 1024,
        devices: vec![],
        subscribe: vec![],
        publish: vec![],
        fault_limit: 3,
        on_limit: OnLimit::HaltProgram,
    }
}

/// One `faulty` program driven by a natively published mode.
fn faulty_spec() -> MachineSpec {
    let mut p = program("faulty", 50_000);
    p.subscribe = vec!["mode".into()];
    p.publish = vec!["probe".into()];
    MachineSpec {
        tick_ms: 10,
        topics: vec![latest("mode", 4), latest("probe", 12)],
        devices: vec![DeviceSpec { name: "motor".into(), kind: DeviceKind::Output { size: 8 } }],
        programs: vec![p],
        natives: vec![NativeSpec { name: "test".into(), publish: vec!["mode".into()] }],
    }
}

fn faulty_machine(mode: u32) -> Machine {
    let bp = Runtime::new().compile(faulty_spec(), &modules(&["faulty"])).unwrap();
    let mut m = Machine::new(&bp, 0, 1);
    assert!(m.native_publish(0, &mode.to_le_bytes()));
    m.step(); // mode becomes visible on the next tick
    m.drain_faults().for_each(drop);
    m
}

fn probe(m: &Machine) -> Option<(u32, u32, u32)> {
    let (_, b) = m.latest(1)?;
    let w = |i: usize| u32::from_le_bytes(b[i..i + 4].try_into().unwrap());
    Some((w(0), w(4), w(8)))
}

#[test]
fn undeclared_device_is_rejected_at_load() {
    let mut spec = faulty_spec();
    spec.programs = vec![program("rogue", 1000)];
    let err = Runtime::new().compile(spec.clone(), &modules(&["rogue"])).err().unwrap();
    match &err {
        LoadError::ForbiddenImport { module, name, .. } => {
            assert_eq!((module.as_str(), name.as_str()), ("dev:motor", "write"));
        }
        other => panic!("unexpected: {other}"),
    }
    println!("{err}");
    // Granting the device makes the same module acceptable.
    spec.programs[0].devices = vec!["motor".into()];
    assert!(Runtime::new().compile(spec, &modules(&["rogue"])).is_ok());
}

#[test]
fn undeclared_topic_is_rejected_at_load() {
    let mut spec = faulty_spec();
    spec.programs[0].publish.clear();
    let err = Runtime::new().compile(spec, &modules(&["faulty"])).err().unwrap();
    assert!(matches!(&err, LoadError::ForbiddenImport { module, name, .. } if module == "probe" && name == "bus_publish"), "{err}");
}

#[test]
fn features_outside_the_accepted_set_are_rejected() {
    let header = [0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00];
    // (type (func (result i32 i32)))  -- multi-value
    let multi_value = [&header[..], &[0x01, 0x06, 0x01, 0x60, 0x00, 0x02, 0x7f, 0x7f]].concat();
    // (memory 1 1 shared)  -- threads
    let shared_memory = [&header[..], &[0x05, 0x04, 0x01, 0x03, 0x01, 0x01]].concat();
    // (func (result v128)) -- SIMD
    let simd = [&header[..], &[0x01, 0x05, 0x01, 0x60, 0x00, 0x01, 0x7b]].concat();
    for (what, bytes) in [("multi-value", multi_value), ("threads", shared_memory), ("simd", simd)] {
        let mut mods = BTreeMap::new();
        mods.insert("faulty.wasm".to_string(), bytes);
        let err = Runtime::new().compile(faulty_spec(), &mods).err().unwrap();
        assert!(matches!(err, LoadError::InvalidModule { .. }), "{what}: {err}");
        println!("{what}: {err}");
    }
}

#[test]
fn module_needing_more_memory_than_granted_is_rejected() {
    let mut spec = faulty_spec();
    spec.programs[0].memory_bytes = 1024;
    let err = Runtime::new().compile(spec, &modules(&["faulty"])).err().unwrap();
    assert!(matches!(err, LoadError::BadExports { .. }), "{err}");
}

#[test]
fn budget_exhaustion_is_a_fault_at_the_same_point_every_time() {
    let run = || {
        let mut m = faulty_machine(1);
        m.step();
        let f = m.faults()[0].clone();
        (f, m.stats(0), m.hash(true))
    };
    let (fault, stats, hash) = run();
    assert_eq!(fault.kind, FaultKind::BudgetExhausted);
    assert_eq!(fault.action, FaultAction::Restarted);
    assert_eq!(stats.fuel_max, 50_000);
    assert_eq!(run(), (fault, stats, hash));
}

#[test]
fn overflow_panics_with_message_and_location_then_restarts() {
    let mut m = faulty_machine(2);
    m.step();
    m.step();
    assert!(m.faults().is_empty());
    m.step(); // 100 + 100 + 100 overflows a u8
    let f = &m.faults()[0];
    assert_eq!(f.kind, FaultKind::Panic);
    assert!(f.detail.contains("attempt to add with overflow"), "{}", f.detail);
    assert!(f.detail.contains("faulty/src/lib.rs:"), "{}", f.detail);
    println!("{}", f.detail);
    // The faulting activation's outputs were dropped: probe still shows 200.
    m.step();
    // After the restart the program state is fresh: activation counter restarted.
    m.step();
    let (a, _, activations) = probe(&m).unwrap();
    assert_eq!(a, 200);
    assert_eq!(activations, 2);
}

#[test]
fn traps_are_faults() {
    for (mode, kinds) in [
        (3, &[FaultKind::MemoryOutOfBounds][..]),
        // Shadow stack runs off the bottom of memory, or the engine's own limit hits.
        (4, &[FaultKind::MemoryOutOfBounds, FaultKind::StackExhausted][..]),
        (5, &[FaultKind::Panic][..]),
    ] {
        let mut m = faulty_machine(mode);
        m.step();
        let f = m.faults().first().unwrap_or_else(|| panic!("mode {mode}: no fault"));
        assert!(kinds.contains(&f.kind), "mode {mode}: {f:?}");
        assert_eq!(f.action, FaultAction::Restarted);
        println!("mode {mode}: {:?}: {}", f.kind, f.detail);
    }
}

#[test]
fn error_return_is_reported_but_keeps_state() {
    let mut m = faulty_machine(6);
    m.step();
    m.step();
    assert_eq!(m.faults().len(), 2);
    assert_eq!(m.faults()[0].kind, FaultKind::ProgramError);
    assert_eq!(m.faults()[0].action, FaultAction::Continued);
    assert_eq!(m.stats(0).faults, 0);
}

#[test]
fn memory_growth_past_the_manifest_limit_fails_cleanly() {
    let mut m = faulty_machine(7);
    m.step();
    m.step();
    assert!(m.faults().is_empty(), "{:?}", m.faults());
    let (grow_result, pages, _) = probe(&m).unwrap();
    assert_eq!(grow_result, u32::MAX, "memory.grow must return -1");
    assert!(pages <= 2);
}

#[test]
fn nan_bit_patterns_are_canonical() {
    let mut m = faulty_machine(8);
    m.step();
    m.step();
    let (a, b, _) = probe(&m).unwrap();
    assert_eq!((a, b), (0x7fc0_0000, 0x7fc0_0000), "f32 NaNs: {a:#x} {b:#x}");
    let mut m = faulty_machine(9);
    m.step();
    m.step();
    let (a, b, _) = probe(&m).unwrap();
    assert_eq!((a, b), (0x7ff8_0000, 0x7ff8_0000), "f64 NaNs: {a:#x} {b:#x}");
}

#[test]
fn repeated_faults_halt_the_machine_and_zero_outputs() {
    let mut spec = faulty_spec();
    spec.programs[0].on_limit = OnLimit::HaltMachine;
    spec.programs[0].fault_limit = 2;
    let mut rogue = program("rogue", 10_000);
    rogue.devices = vec!["motor".into()];
    spec.programs.push(rogue);
    let bp = Runtime::new().compile(spec, &modules(&["faulty", "rogue"])).unwrap();
    let mut m = Machine::new(&bp, 0, 1);
    m.native_publish(0, &1u32.to_le_bytes());
    m.step();
    assert_eq!(m.output(0), [2000i32.to_le_bytes(), 2000i32.to_le_bytes()].concat());
    for _ in 0..3 {
        assert!(!m.halted());
        m.step();
    }
    assert!(m.halted());
    assert_eq!(m.faults().last().unwrap().action, FaultAction::MachineHalted);
    assert_eq!(m.output(0), [0u8; 8]);
    m.step();
    assert_eq!(m.output(0), [0u8; 8]);
}

#[test]
fn per_program_random_streams_depend_on_seed_machine_and_nothing_else() {
    let bp = Runtime::new().compile(faulty_spec(), &modules(&["faulty"])).unwrap();
    let draw = |id, seed| {
        let mut m = Machine::new(&bp, id, seed);
        m.step();
        m.step();
        probe(&m).unwrap().0
    };
    assert_eq!(draw(3, 7), draw(3, 7));
    assert_ne!(draw(3, 7), draw(4, 7));
    assert_ne!(draw(3, 7), draw(3, 8));
}
