//! One robot: a set of isolated WebAssembly programs, a message bus, devices,
//! and the latch / run / commit tick.

use crate::hash::Hasher;
use crate::spec::*;
use alloc::collections::{BTreeMap, BTreeSet, VecDeque};
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;
use core::ops::Range;
use wasmi::errors::HostError;
use wasmi::{
    Caller, CompilationMode, Config, Engine, Error, ExternType, Linker, Memory, Module, Store,
    StoreLimits, StoreLimitsBuilder, TrapCode, TypedFunc,
};

const PAGE: u64 = 65536;
const MAX_MESSAGE: u32 = 4096;
const MAX_LOG_LINE: usize = 200;
const MAX_LOG_LINES_PER_TICK: usize = 64;
const NO_STAMP: u64 = u64::MAX;
/// Staging id for native participants; sorts after every program.
const NATIVE: u32 = u32::MAX;

// ---------------------------------------------------------------------------
// Errors and faults
// ---------------------------------------------------------------------------

/// Why a manifest or module was refused. Nothing runs when this is returned.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LoadError {
    Manifest(String),
    MissingModule { program: String, module: String },
    /// Not valid WebAssembly, or uses a feature outside the accepted set.
    InvalidModule { program: String, reason: String },
    /// Imports something the manifest does not grant.
    ForbiddenImport { program: String, module: String, name: String, reason: String },
    BadExports { program: String, reason: String },
    Instantiate { program: String, reason: String },
}

impl fmt::Display for LoadError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            LoadError::Manifest(m) => write!(f, "manifest: {m}"),
            LoadError::MissingModule { program, module } => {
                write!(f, "program `{program}`: module `{module}` not provided")
            }
            LoadError::InvalidModule { program, reason } => {
                write!(f, "program `{program}`: module rejected: {reason}")
            }
            LoadError::ForbiddenImport { program, module, name, reason } => {
                write!(f, "program `{program}`: import `{module}`.`{name}` refused: {reason}")
            }
            LoadError::BadExports { program, reason } => write!(f, "program `{program}`: {reason}"),
            LoadError::Instantiate { program, reason } => {
                write!(f, "program `{program}`: cannot instantiate: {reason}")
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultKind {
    BudgetExhausted,
    Panic,
    MemoryOutOfBounds,
    DivisionByZero,
    StackExhausted,
    Unreachable,
    OtherTrap,
    /// A host API call was misused (bad pointer, wrong message size...).
    HostCall,
    /// `tick` returned an error code. The program keeps its state.
    ProgramError,
    /// `init` failed after a restart.
    InitFailed,
}

impl FaultKind {
    /// Stable code used in the `sys.fault` message.
    pub fn code(self) -> u32 {
        self as u32 + 1
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultAction {
    /// Nothing was discarded (soft `ProgramError`).
    Continued,
    Restarted,
    ProgramHalted,
    MachineHalted,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Fault {
    pub tick: u64,
    pub machine: u32,
    pub program: u32,
    pub kind: FaultKind,
    /// Panic message and source location, or the trap description.
    pub detail: String,
    pub action: FaultAction,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LogLine {
    pub tick: u64,
    pub program: u32,
    pub text: String,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ProgramStats {
    pub activations: u64,
    pub fuel_total: u64,
    pub fuel_max: u64,
    pub faults: u32,
    pub running: bool,
    pub memory_bytes: u32,
}

// ---------------------------------------------------------------------------
// Runtime and blueprint
// ---------------------------------------------------------------------------

/// The execution engine with the one accepted WebAssembly feature set.
#[derive(Clone)]
pub struct Runtime {
    engine: Engine,
}

impl Default for Runtime {
    fn default() -> Self {
        Self::new()
    }
}

impl Runtime {
    pub fn new() -> Self {
        let mut c = Config::default();
        c.consume_fuel(true)
            // Lazy translation would charge translation fuel to whichever
            // instance happens to call a function first.
            .compilation_mode(CompilationMode::Eager)
            .allow_start_fn(false)
            // WebAssembly 1.0 + sign-extension + bulk-memory, nothing else.
            .wasm_mutable_global(true)
            .wasm_sign_extension(true)
            .wasm_bulk_memory(true)
            .wasm_saturating_float_to_int(false)
            .wasm_multi_value(false)
            .wasm_multi_memory(false)
            .wasm_reference_types(false)
            .wasm_tail_call(false)
            .wasm_extended_const(false)
            .wasm_custom_page_sizes(false)
            .wasm_wide_arithmetic(false)
            .floats(true)
            .set_max_recursion_depth(512)
            .set_max_stack_height(64 * 1024)
            .set_max_cached_stacks(64);
        Self { engine: Engine::new(&c) }
    }

    /// Validate a manifest and its modules. Every rule that can be checked
    /// before running is checked here.
    pub fn compile(
        &self,
        spec: MachineSpec,
        modules: &BTreeMap<String, Vec<u8>>,
    ) -> Result<Arc<Blueprint>, LoadError> {
        Blueprint::build(self.engine.clone(), spec, modules).map(Arc::new)
    }
}

/// A validated manifest with compiled modules. Shared by every machine built
/// from it, so a module is compiled once however many robots run it.
pub struct Blueprint {
    engine: Engine,
    spec: MachineSpec,
    progs: Vec<ProgBlueprint>,
    /// Per topic: programs with a queue on it.
    queue_subs: Vec<Vec<u32>>,
    /// Per device: programs that receive its packets.
    rx_users: Vec<Vec<u32>>,
    native_topics: Vec<bool>,
    fault_topic: Option<usize>,
}

struct ProgBlueprint {
    module: Module,
    linker: Linker<Ctx>,
}

fn manifest_err<T>(msg: String) -> Result<T, LoadError> {
    Err(LoadError::Manifest(msg))
}

impl Blueprint {
    pub fn spec(&self) -> &MachineSpec {
        &self.spec
    }
    pub fn topic(&self, name: &str) -> Option<usize> {
        self.spec.topics.iter().position(|t| t.name == name)
    }
    pub fn device(&self, name: &str) -> Option<usize> {
        self.spec.devices.iter().position(|d| d.name == name)
    }
    pub fn program(&self, name: &str) -> Option<usize> {
        self.spec.programs.iter().position(|p| p.name == name)
    }

    fn build(
        engine: Engine,
        spec: MachineSpec,
        modules: &BTreeMap<String, Vec<u8>>,
    ) -> Result<Self, LoadError> {
        if spec.tick_ms == 0 {
            return manifest_err("tick_ms must be at least 1".into());
        }
        let mut names = BTreeSet::new();
        for t in &spec.topics {
            if !names.insert(t.name.as_str()) || t.name == "sys" || t.name.starts_with("dev:") {
                return manifest_err(format!("topic name `{}` is duplicate or reserved", t.name));
            }
            if t.size == 0 || t.size > MAX_MESSAGE {
                return manifest_err(format!("topic `{}`: size must be 1..={MAX_MESSAGE}", t.name));
            }
            if t.kind == (TopicKind::Queue { capacity: 0 }) {
                return manifest_err(format!("topic `{}`: queue capacity must be at least 1", t.name));
            }
        }
        let mut names = BTreeSet::new();
        for d in &spec.devices {
            if !names.insert(d.name.as_str()) {
                return manifest_err(format!("duplicate device `{}`", d.name));
            }
        }
        let topic_of = |name: &str| spec.topics.iter().position(|t| t.name == name);
        let device_of = |name: &str| spec.devices.iter().position(|d| d.name == name);

        let mut native_topics = vec![false; spec.topics.len()];
        for n in &spec.natives {
            for t in &n.publish {
                match topic_of(t) {
                    Some(i) => native_topics[i] = true,
                    None => return manifest_err(format!("native `{}`: unknown topic `{t}`", n.name)),
                }
            }
        }

        let mut queue_subs = vec![Vec::new(); spec.topics.len()];
        let mut rx_users = vec![Vec::new(); spec.devices.len()];
        let mut compiled: BTreeMap<&str, Module> = BTreeMap::new();
        let mut progs = Vec::new();
        let mut names = BTreeSet::new();

        for (pi, p) in spec.programs.iter().enumerate() {
            let name = &p.name;
            if !names.insert(name.as_str()) {
                return manifest_err(format!("duplicate program `{name}`"));
            }
            if p.period_ticks == 0 || p.phase >= p.period_ticks {
                return manifest_err(format!("program `{name}`: need period_ticks >= 1 and phase < period"));
            }
            if p.budget == 0 {
                return manifest_err(format!("program `{name}`: budget must be positive"));
            }

            let mut linker = <Linker<Ctx>>::new(&engine);
            let mut granted: BTreeSet<(String, &'static str)> = BTreeSet::new();
            let define = |res: Result<&mut Linker<Ctx>, wasmi::errors::LinkerError>| {
                res.map(|_| ()).map_err(|e| LoadError::Manifest(format!("program `{name}`: {e}")))
            };

            define_sys(&mut linker, &mut granted);
            for t in &p.subscribe {
                let Some(ti) = topic_of(t) else {
                    return manifest_err(format!("program `{name}`: unknown topic `{t}`"));
                };
                let kind = spec.topics[ti].kind;
                let size = spec.topics[ti].size as usize;
                if matches!(kind, TopicKind::Queue { .. }) {
                    queue_subs[ti].push(pi as u32);
                }
                granted.insert((t.clone(), "bus_read"));
                define(linker.func_wrap(
                    t,
                    "bus_read",
                    move |mut caller: Caller<'_, Ctx>, ptr: i32, len: i32| -> Result<i64, Error> {
                        let (mem, ctx) = guest(&mut caller)?;
                        let Some(r) = range(ptr, len, mem.len()) else {
                            return Err(abort(ctx, "bus read: pointer out of bounds"));
                        };
                        if r.len() != size {
                            return Err(abort(ctx, "bus read: wrong message size for topic"));
                        }
                        match kind {
                            TopicKind::Latest => {
                                let slot = &ctx.io.latest[ti];
                                if slot.stamp == NO_STAMP {
                                    return Ok(-1);
                                }
                                mem[r].copy_from_slice(&slot.data);
                                Ok(slot.stamp as i64)
                            }
                            TopicKind::Queue { .. } => {
                                let q = ctx.queues[ti].as_mut().expect("queue exists for subscriber");
                                match q.items.pop_front() {
                                    Some((stamp, data)) => {
                                        mem[r].copy_from_slice(&data);
                                        Ok(stamp as i64)
                                    }
                                    None => Ok(-1),
                                }
                            }
                        }
                    },
                ))?;
            }
            for t in &p.publish {
                let Some(ti) = topic_of(t) else {
                    return manifest_err(format!("program `{name}`: unknown topic `{t}`"));
                };
                if t == FAULT_TOPIC {
                    return manifest_err(format!("program `{name}`: `{FAULT_TOPIC}` is published by the runtime only"));
                }
                let size = spec.topics[ti].size as usize;
                granted.insert((t.clone(), "bus_publish"));
                define(linker.func_wrap(
                    t,
                    "bus_publish",
                    move |mut caller: Caller<'_, Ctx>, ptr: i32, len: i32| -> Result<(), Error> {
                        let (mem, ctx) = guest(&mut caller)?;
                        let Some(r) = range(ptr, len, mem.len()) else {
                            return Err(abort(ctx, "bus publish: pointer out of bounds"));
                        };
                        if r.len() != size {
                            return Err(abort(ctx, "bus publish: wrong message size for topic"));
                        }
                        ctx.io.staged.push(ctx.prog, Target::Publish(ti as u32), &mem[r]);
                        Ok(())
                    },
                ))?;
            }
            for d in &p.devices {
                let Some(di) = device_of(d) else {
                    return manifest_err(format!("program `{name}`: unknown device `{d}`"));
                };
                let module = format!("dev:{d}");
                match spec.devices[di].kind {
                    DeviceKind::Input { .. } => {
                        granted.insert((module.clone(), "read"));
                        define(linker.func_wrap(
                            &module,
                            "read",
                            move |mut caller: Caller<'_, Ctx>, ptr: i32, len: i32| -> Result<i32, Error> {
                                let (mem, ctx) = guest(&mut caller)?;
                                let Some(r) = range(ptr, len, mem.len()) else {
                                    return Err(abort(ctx, "device read: pointer out of bounds"));
                                };
                                let src = &ctx.io.dev_in[di];
                                let n = r.len().min(src.len());
                                mem[r.start..r.start + n].copy_from_slice(&src[..n]);
                                Ok(n as i32)
                            },
                        ))?;
                    }
                    DeviceKind::Output { size } => {
                        granted.insert((module.clone(), "write"));
                        define(linker.func_wrap(
                            &module,
                            "write",
                            move |mut caller: Caller<'_, Ctx>, ptr: i32, len: i32| -> Result<(), Error> {
                                let (mem, ctx) = guest(&mut caller)?;
                                let Some(r) = range(ptr, len, mem.len()) else {
                                    return Err(abort(ctx, "device write: pointer out of bounds"));
                                };
                                if r.len() != size as usize {
                                    return Err(abort(ctx, "device write: wrong record size"));
                                }
                                ctx.io.staged.push(ctx.prog, Target::Write(di as u32), &mem[r]);
                                Ok(())
                            },
                        ))?;
                    }
                    DeviceKind::Packet { max_len, tx_capacity, .. } => {
                        rx_users[di].push(pi as u32);
                        granted.insert((module.clone(), "recv"));
                        granted.insert((module.clone(), "send"));
                        define(linker.func_wrap(
                            &module,
                            "recv",
                            move |mut caller: Caller<'_, Ctx>, ptr: i32, cap: i32| -> Result<i32, Error> {
                                let (mem, ctx) = guest(&mut caller)?;
                                let Some(r) = range(ptr, cap, mem.len()) else {
                                    return Err(abort(ctx, "device recv: pointer out of bounds"));
                                };
                                let q = ctx.rx[di].as_mut().expect("rx queue exists for user");
                                match q.items.pop_front() {
                                    Some((_, data)) => {
                                        let n = r.len().min(data.len());
                                        mem[r.start..r.start + n].copy_from_slice(&data[..n]);
                                        Ok(n as i32)
                                    }
                                    None => Ok(-1),
                                }
                            },
                        ))?;
                        define(linker.func_wrap(
                            &module,
                            "send",
                            move |mut caller: Caller<'_, Ctx>, ptr: i32, len: i32| -> Result<i32, Error> {
                                let (mem, ctx) = guest(&mut caller)?;
                                let Some(r) = range(ptr, len, mem.len()) else {
                                    return Err(abort(ctx, "device send: pointer out of bounds"));
                                };
                                if r.len() > max_len as usize {
                                    return Err(abort(ctx, "device send: packet too long"));
                                }
                                if ctx.sent[di] >= tx_capacity {
                                    return Ok(-1);
                                }
                                ctx.sent[di] += 1;
                                ctx.io.staged.push(ctx.prog, Target::Send(di as u32), &mem[r]);
                                Ok(0)
                            },
                        ))?;
                    }
                }
            }

            let module = match compiled.get(p.module.as_str()) {
                Some(m) => m.clone(),
                None => {
                    let Some(bytes) = modules.get(&p.module) else {
                        return Err(LoadError::MissingModule { program: name.clone(), module: p.module.clone() });
                    };
                    let m = Module::new(&engine, bytes).map_err(|e| LoadError::InvalidModule {
                        program: name.clone(),
                        reason: e.to_string(),
                    })?;
                    compiled.insert(p.module.as_str(), m.clone());
                    m
                }
            };

            for import in module.imports() {
                let (m, n) = (import.module(), import.name());
                let ok = matches!(import.ty(), ExternType::Func(_))
                    && granted.iter().any(|(gm, gn)| gm == m && *gn == n);
                if ok {
                    continue;
                }
                let reason = if let Some(dev) = m.strip_prefix("dev:") {
                    if device_of(dev).is_none() {
                        format!("machine has no device `{dev}`")
                    } else if !p.devices.iter().any(|d| d == dev) {
                        format!("device `{dev}` is not in the program's device list")
                    } else {
                        format!("device `{dev}` has no operation `{n}`")
                    }
                } else if topic_of(m).is_some() {
                    let list = if n == "bus_publish" { "publish" } else { "subscribe" };
                    format!("topic `{m}` is not in the program's {list} list")
                } else {
                    "not part of the host API".to_string()
                };
                return Err(LoadError::ForbiddenImport {
                    program: name.clone(),
                    module: m.to_string(),
                    name: n.to_string(),
                    reason,
                });
            }

            let bad = |reason: String| Err(LoadError::BadExports { program: name.clone(), reason });
            match module.get_export("memory") {
                Some(ExternType::Memory(mt)) => {
                    if mt.minimum() * PAGE > p.memory_bytes as u64 {
                        return bad(format!(
                            "needs {} kB of memory at start, manifest allows {} kB",
                            mt.minimum() * PAGE / 1024,
                            p.memory_bytes / 1024
                        ));
                    }
                }
                _ => return bad("must export its memory as `memory`".into()),
            }
            for f in ["init", "tick"] {
                if !matches!(module.get_export(f), Some(ExternType::Func(_))) {
                    return bad(format!("must export a function `{f}`"));
                }
            }
            progs.push(ProgBlueprint { module, linker });
        }

        let fault_topic = topic_of(FAULT_TOPIC);
        if let Some(i) = fault_topic {
            if spec.topics[i].size != FAULT_MSG_SIZE {
                return manifest_err(format!("topic `{FAULT_TOPIC}` must have size {FAULT_MSG_SIZE}"));
            }
        }
        let bp = Blueprint { engine, spec, progs, queue_subs, rx_users, native_topics, fault_topic };

        // Trial instantiation catches signature mismatches against the host API.
        for pi in 0..bp.progs.len() {
            let mut io = Io::new(&bp.spec);
            let ctx = Ctx::new(&bp, pi, 0, 0);
            if let Err((_, reason)) = bp.instantiate(pi, ctx, &mut io, false) {
                return Err(LoadError::Instantiate { program: bp.spec.programs[pi].name.clone(), reason });
            }
        }
        Ok(bp)
    }

    /// Create an instance of program `pi`. With `run_init`, also calls `init`.
    fn instantiate(
        &self,
        pi: usize,
        ctx: Ctx,
        io: &mut Io,
        run_init: bool,
    ) -> Result<Instance, (FaultKind, String)> {
        let spec = &self.spec.programs[pi];
        let bp = &self.progs[pi];
        let mut store = Store::new(&self.engine, ctx);
        store.limiter(|c| &mut c.limits);
        let fail = |e: Error| (FaultKind::InitFailed, e.to_string());
        store.set_fuel(spec.budget).map_err(fail)?;
        let inst = bp.linker.instantiate_and_start(&mut store, &bp.module).map_err(fail)?;
        let memory = inst.get_memory(&store, "memory");
        store.data_mut().memory = memory;
        let init = inst.get_typed_func::<(), ()>(&store, "init").map_err(fail)?;
        let tick = inst.get_typed_func::<(), i32>(&store, "tick").map_err(fail)?;
        if run_init {
            store.set_fuel(spec.budget).map_err(fail)?;
            core::mem::swap(&mut store.data_mut().io, io);
            let res = init.call(&mut store, ());
            core::mem::swap(&mut store.data_mut().io, io);
            if let Err(e) = res {
                let (kind, detail) = classify(&mut store, e);
                return Err((kind, format!("init: {detail} ({kind:?})")));
            }
        }
        Ok(Instance { store, tick })
    }
}

// ---------------------------------------------------------------------------
// Host API
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct HostAbort;
impl fmt::Display for HostAbort {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str("aborted by host")
    }
}
impl HostError for HostAbort {}

fn abort(ctx: &mut Ctx, why: &str) -> Error {
    ctx.pending = Some((FaultKind::HostCall, why.to_string()));
    Error::host(HostAbort)
}

fn guest<'a>(caller: &'a mut Caller<'_, Ctx>) -> Result<(&'a mut [u8], &'a mut Ctx), Error> {
    let Some(mem) = caller.data().memory else {
        return Err(Error::new("program has no memory"));
    };
    Ok(mem.data_and_store_mut(caller))
}

fn range(ptr: i32, len: i32, mem_len: usize) -> Option<Range<usize>> {
    let start = ptr as u32 as usize;
    let end = start.checked_add(len as u32 as usize)?;
    (end <= mem_len).then_some(start..end)
}

fn define_sys(linker: &mut Linker<Ctx>, granted: &mut BTreeSet<(String, &'static str)>) {
    for n in ["tick", "tick_ms", "rand", "machine_id", "log", "panic"] {
        granted.insert(("sys".to_string(), n));
    }
    let ok = "sys functions are defined once";
    linker.func_wrap("sys", "tick", |c: Caller<'_, Ctx>| c.data().io.tick as i64).expect(ok);
    linker.func_wrap("sys", "tick_ms", |c: Caller<'_, Ctx>| c.data().io.tick_ms as i32).expect(ok);
    linker.func_wrap("sys", "machine_id", |c: Caller<'_, Ctx>| c.data().machine_id as i32).expect(ok);
    linker
        .func_wrap("sys", "rand", |mut c: Caller<'_, Ctx>| {
            let ctx = c.data_mut();
            ctx.rng = splitmix(ctx.rng);
            mix(ctx.rng) as i64
        })
        .expect(ok);
    linker
        .func_wrap("sys", "log", |mut c: Caller<'_, Ctx>, ptr: i32, len: i32| -> Result<(), Error> {
            let (mem, ctx) = guest(&mut c)?;
            let Some(r) = range(ptr, len, mem.len()) else {
                return Err(abort(ctx, "log: pointer out of bounds"));
            };
            if ctx.io.log_enabled && ctx.io.logs.len() < MAX_LOG_LINES_PER_TICK {
                let text = &mem[r.start..r.end.min(r.start + MAX_LOG_LINE)];
                ctx.io.logs.push(LogLine {
                    tick: ctx.io.tick,
                    program: ctx.prog,
                    text: String::from_utf8_lossy(text).into_owned(),
                });
            }
            Ok(())
        })
        .expect(ok);
    linker
        .func_wrap(
            "sys",
            "panic",
            |mut c: Caller<'_, Ctx>, msg: i32, msg_len: i32, file: i32, file_len: i32, line: i32| -> Result<(), Error> {
                let (mem, ctx) = guest(&mut c)?;
                let text = |ptr, len: i32| match range(ptr, len.min(MAX_LOG_LINE as i32), mem.len()) {
                    Some(r) => String::from_utf8_lossy(&mem[r]).into_owned(),
                    None => String::from("?"),
                };
                let detail = format!("{} at {}:{}", text(msg, msg_len), text(file, file_len), line as u32);
                ctx.pending = Some((FaultKind::Panic, detail));
                Err(Error::host(HostAbort))
            },
        )
        .expect(ok);
}

fn splitmix(s: u64) -> u64 {
    s.wrapping_add(0x9E37_79B9_7F4A_7C15)
}
fn mix(mut z: u64) -> u64 {
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Turn a failed call into a fault kind and description.
fn classify(store: &mut Store<Ctx>, e: Error) -> (FaultKind, String) {
    if let Some(p) = store.data_mut().pending.take() {
        return p;
    }
    let kind = match e.as_trap_code() {
        Some(TrapCode::OutOfFuel) => FaultKind::BudgetExhausted,
        Some(TrapCode::MemoryOutOfBounds) => FaultKind::MemoryOutOfBounds,
        Some(TrapCode::IntegerDivisionByZero) => FaultKind::DivisionByZero,
        Some(TrapCode::StackOverflow) => FaultKind::StackExhausted,
        Some(TrapCode::UnreachableCodeReached) => FaultKind::Unreachable,
        _ => FaultKind::OtherTrap,
    };
    (kind, e.to_string())
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
enum Target {
    Publish(u32),
    Write(u32),
    Send(u32),
}

#[derive(Clone, Copy)]
struct Item {
    source: u32,
    target: Target,
    start: u32,
    len: u32,
}

/// Outputs produced during the run phase, applied together at commit.
#[derive(Default)]
struct Staged {
    items: Vec<Item>,
    bytes: Vec<u8>,
}

impl Staged {
    fn push(&mut self, source: u32, target: Target, data: &[u8]) {
        let start = self.bytes.len() as u32;
        self.bytes.extend_from_slice(data);
        self.items.push(Item { source, target, start, len: data.len() as u32 });
    }
    fn mark(&self) -> (usize, usize) {
        (self.items.len(), self.bytes.len())
    }
    fn rollback(&mut self, mark: (usize, usize)) {
        self.items.truncate(mark.0);
        self.bytes.truncate(mark.1);
    }
}

struct Slot {
    stamp: u64,
    data: Vec<u8>,
}

/// What every program of a machine sees during the run phase. It is moved
/// into the running program's store for the duration of the call.
#[derive(Default)]
struct Io {
    tick: u64,
    tick_ms: u32,
    latest: Vec<Slot>,
    dev_in: Vec<Vec<u8>>,
    staged: Staged,
    logs: Vec<LogLine>,
    log_enabled: bool,
}

impl Io {
    fn new(spec: &MachineSpec) -> Self {
        Io {
            tick: 0,
            tick_ms: spec.tick_ms,
            latest: spec
                .topics
                .iter()
                .map(|t| Slot { stamp: NO_STAMP, data: vec![0; t.size as usize] })
                .collect(),
            dev_in: spec.devices.iter().map(|_| Vec::new()).collect(),
            staged: Staged::default(),
            logs: Vec::new(),
            log_enabled: false,
        }
    }
}

struct Queue {
    items: VecDeque<(u64, Vec<u8>)>,
    capacity: usize,
    dropped: u64,
}

impl Queue {
    fn new(capacity: u16) -> Self {
        Queue { items: VecDeque::new(), capacity: capacity as usize, dropped: 0 }
    }
    fn push(&mut self, stamp: u64, data: &[u8]) {
        if self.items.len() == self.capacity {
            self.items.pop_front();
            self.dropped += 1;
        }
        self.items.push_back((stamp, data.to_vec()));
    }
    fn hash(&self, h: &mut Hasher) {
        h.u64(self.dropped);
        h.u64(self.items.len() as u64);
        for (stamp, data) in &self.items {
            h.u64(*stamp);
            h.bytes(data);
        }
    }
}

/// Host-side state of one program; lives in its wasmi store.
struct Ctx {
    machine_id: u32,
    prog: u32,
    limits: StoreLimits,
    memory: Option<Memory>,
    rng: u64,
    /// Indexed by topic; `Some` for queue topics this program subscribes to.
    queues: Vec<Option<Queue>>,
    /// Indexed by device; `Some` for packet devices this program may use.
    rx: Vec<Option<Queue>>,
    /// Packets sent in the current activation, per device.
    sent: Vec<u16>,
    io: Io,
    pending: Option<(FaultKind, String)>,
}

impl Ctx {
    fn new(bp: &Blueprint, pi: usize, machine_id: u32, seed: u64) -> Self {
        let p = &bp.spec.programs[pi];
        let queues = bp
            .spec
            .topics
            .iter()
            .enumerate()
            .map(|(ti, t)| match t.kind {
                TopicKind::Queue { capacity } if bp.queue_subs[ti].contains(&(pi as u32)) => {
                    Some(Queue::new(capacity))
                }
                _ => None,
            })
            .collect();
        let rx = bp
            .spec
            .devices
            .iter()
            .enumerate()
            .map(|(di, d)| match d.kind {
                DeviceKind::Packet { rx_capacity, .. } if bp.rx_users[di].contains(&(pi as u32)) => {
                    Some(Queue::new(rx_capacity))
                }
                _ => None,
            })
            .collect();
        Ctx {
            machine_id,
            prog: pi as u32,
            limits: limits(p.memory_bytes),
            memory: None,
            rng: mix(seed ^ mix(((machine_id as u64) << 32) | pi as u64)),
            queues,
            rx,
            sent: vec![0; bp.spec.devices.len()],
            io: Io::default(),
            pending: None,
        }
    }
}

fn limits(memory_bytes: u32) -> StoreLimits {
    StoreLimitsBuilder::new().memory_size(memory_bytes as usize).memories(1).tables(1).instances(1).build()
}

struct Instance {
    store: Store<Ctx>,
    tick: TypedFunc<(), i32>,
}

struct Prog {
    /// `None` once the program is halted.
    inst: Option<Instance>,
    stats: ProgramStats,
}

/// One robot.
pub struct Machine {
    bp: Arc<Blueprint>,
    id: u32,
    halted: bool,
    io: Io,
    progs: Vec<Prog>,
    /// Sticky actuator registers, by device.
    outputs: Vec<Vec<u8>>,
    /// Packets sent in the last tick, by device.
    tx: Vec<Vec<Vec<u8>>>,
    faults: Vec<Fault>,
    fault_count: u64,
    /// Test hook: run programs in reverse order. Results must not change.
    pub reverse_run_order: bool,
    recording: Option<Vec<u8>>,
}

impl Machine {
    pub fn new(bp: &Arc<Blueprint>, id: u32, seed: u64) -> Self {
        let spec = &bp.spec;
        let mut m = Machine {
            bp: bp.clone(),
            id,
            halted: false,
            io: Io::new(spec),
            progs: Vec::new(),
            outputs: spec
                .devices
                .iter()
                .map(|d| match d.kind {
                    DeviceKind::Output { size } => vec![0; size as usize],
                    _ => Vec::new(),
                })
                .collect(),
            tx: spec.devices.iter().map(|_| Vec::new()).collect(),
            faults: Vec::new(),
            fault_count: 0,
            reverse_run_order: false,
            recording: None,
        };
        for pi in 0..spec.programs.len() {
            let ctx = Ctx::new(bp, pi, id, seed);
            let mut prog = Prog { inst: None, stats: ProgramStats::default() };
            match bp.instantiate(pi, ctx, &mut m.io, true) {
                Ok(inst) => prog.inst = Some(inst),
                Err((kind, detail)) => {
                    prog.stats.faults = 1;
                    m.record_fault(pi, kind, detail, FaultAction::ProgramHalted);
                }
            }
            m.progs.push(prog);
        }
        m
    }

    pub fn id(&self) -> u32 {
        self.id
    }
    pub fn blueprint(&self) -> &Arc<Blueprint> {
        &self.bp
    }
    /// The tick that the next `step` will run.
    pub fn tick(&self) -> u64 {
        self.io.tick
    }
    pub fn halted(&self) -> bool {
        self.halted
    }
    pub fn set_logging(&mut self, on: bool) {
        self.io.log_enabled = on;
    }

    // --- latch phase -------------------------------------------------------

    /// Latch a sensor register. The value stays until replaced.
    pub fn set_input(&mut self, device: usize, data: &[u8]) {
        debug_assert!(matches!(self.bp.spec.devices[device].kind, DeviceKind::Input { .. }));
        if self.io.dev_in[device] == data {
            return;
        }
        self.record(REC_INPUT, device, data);
        let slot = &mut self.io.dev_in[device];
        slot.clear();
        slot.extend_from_slice(data);
    }

    /// Deliver a received packet to every program that may use the device.
    pub fn push_rx(&mut self, device: usize, data: &[u8]) {
        self.record(REC_RX, device, data);
        let tick = self.io.tick;
        for &pi in &self.bp.rx_users[device] {
            if let Some(inst) = &mut self.progs[pi as usize].inst {
                if let Some(q) = &mut inst.store.data_mut().rx[device] {
                    q.push(tick, data);
                }
            }
        }
    }

    /// Publish on behalf of a native participant. Visible from the next tick,
    /// like any other message. Returns `false` if no native may publish there
    /// or the size is wrong.
    pub fn native_publish(&mut self, topic: usize, data: &[u8]) -> bool {
        let Some(t) = self.bp.spec.topics.get(topic) else { return false };
        if !self.bp.native_topics[topic] || t.size as usize != data.len() {
            return false;
        }
        self.record(REC_NATIVE, topic, data);
        self.io.staged.push(NATIVE, Target::Publish(topic as u32), data);
        true
    }

    // --- run + commit ------------------------------------------------------

    /// Run every due program against the latched inputs, then commit their
    /// outputs. Call after the inputs for this tick have been latched.
    pub fn step(&mut self) {
        self.record(REC_STEP, 0, &[]);
        self.io.logs.clear();
        for t in &mut self.tx {
            t.clear();
        }
        let tick = self.io.tick;
        let n = self.progs.len();
        if !self.halted {
            for k in 0..n {
                let pi = if self.reverse_run_order { n - 1 - k } else { k };
                let spec = &self.bp.spec.programs[pi];
                if tick % spec.period_ticks as u64 == spec.phase as u64 {
                    self.activate(pi);
                }
                if self.halted {
                    break;
                }
            }
        }
        self.commit();
        self.io.tick += 1;
    }

    fn activate(&mut self, pi: usize) {
        let bp = self.bp.clone();
        let spec = &bp.spec.programs[pi];
        let Some(mut inst) = self.progs[pi].inst.take() else { return };
        let mark = self.io.staged.mark();

        inst.store.data_mut().sent.fill(0);
        let _ = inst.store.set_fuel(spec.budget);
        core::mem::swap(&mut inst.store.data_mut().io, &mut self.io);
        let result = inst.tick.call(&mut inst.store, ());
        core::mem::swap(&mut inst.store.data_mut().io, &mut self.io);
        let used = spec.budget - inst.store.get_fuel().unwrap_or(0);

        let stats = &mut self.progs[pi].stats;
        stats.activations += 1;
        stats.fuel_total += used;
        stats.fuel_max = stats.fuel_max.max(used);

        let (kind, detail) = match result {
            Ok(0) => {
                self.progs[pi].inst = Some(inst);
                return;
            }
            Ok(code) => {
                // The program returned normally, so its memory is consistent
                // and its outputs stand. Report, but keep the instance.
                self.progs[pi].inst = Some(inst);
                self.record_fault(pi, FaultKind::ProgramError, format!("tick returned error {code}"), FaultAction::Continued);
                return;
            }
            Err(e) => classify(&mut inst.store, e),
        };

        // Hard fault: drop this activation's outputs and the instance, whose
        // memory may be half-updated.
        self.io.staged.rollback(mark);
        let mut ctx = inst.store.into_data();
        ctx.memory = None;
        ctx.limits = limits(spec.memory_bytes);
        self.progs[pi].stats.faults += 1;

        if self.progs[pi].stats.faults > spec.fault_limit {
            match spec.on_limit {
                OnLimit::HaltProgram => self.record_fault(pi, kind, detail, FaultAction::ProgramHalted),
                OnLimit::HaltMachine => {
                    self.record_fault(pi, kind, detail, FaultAction::MachineHalted);
                    self.halted = true;
                    self.io.staged.items.clear();
                    self.io.staged.bytes.clear();
                    for o in &mut self.outputs {
                        o.fill(0);
                    }
                }
            }
            return;
        }
        match bp.instantiate(pi, ctx, &mut self.io, true) {
            Ok(inst) => {
                self.progs[pi].inst = Some(inst);
                self.record_fault(pi, kind, detail, FaultAction::Restarted);
            }
            Err((init_kind, init_detail)) => {
                self.io.staged.rollback(mark);
                self.record_fault(pi, kind, detail, FaultAction::ProgramHalted);
                self.record_fault(pi, init_kind, init_detail, FaultAction::ProgramHalted);
            }
        }
    }

    fn record_fault(&mut self, pi: usize, kind: FaultKind, detail: String, action: FaultAction) {
        self.fault_count += 1;
        self.faults.push(Fault { tick: self.io.tick, machine: self.id, program: pi as u32, kind, detail, action });
    }

    fn commit(&mut self) {
        let tick = self.io.tick;
        let mut staged = core::mem::take(&mut self.io.staged);
        // Apply in program order whatever order the programs ran in.
        staged.items.sort_by_key(|i| i.source);
        for item in &staged.items {
            let data = &staged.bytes[item.start as usize..(item.start + item.len) as usize];
            match item.target {
                Target::Publish(ti) => self.deliver(ti as usize, tick, data),
                Target::Write(di) => self.outputs[di as usize].copy_from_slice(data),
                Target::Send(di) => self.tx[di as usize].push(data.to_vec()),
            }
        }
        staged.items.clear();
        staged.bytes.clear();
        self.io.staged = staged;

        if let Some(ti) = self.bp.fault_topic {
            let start = self.faults.len() - self.faults.iter().rev().take_while(|f| f.tick == tick).count();
            for i in start..self.faults.len() {
                let f = &self.faults[i];
                let mut msg = [0u8; FAULT_MSG_SIZE as usize];
                msg[0..4].copy_from_slice(&(f.tick as u32).to_le_bytes());
                msg[4..8].copy_from_slice(&f.program.to_le_bytes());
                msg[8..12].copy_from_slice(&f.kind.code().to_le_bytes());
                self.deliver(ti, tick, &msg);
            }
        }
    }

    fn deliver(&mut self, ti: usize, tick: u64, data: &[u8]) {
        match self.bp.spec.topics[ti].kind {
            TopicKind::Latest => {
                let slot = &mut self.io.latest[ti];
                slot.stamp = tick;
                slot.data.copy_from_slice(data);
            }
            TopicKind::Queue { .. } => {
                for &pi in &self.bp.queue_subs[ti] {
                    if let Some(inst) = &mut self.progs[pi as usize].inst {
                        if let Some(q) = &mut inst.store.data_mut().queues[ti] {
                            q.push(tick, data);
                        }
                    }
                }
            }
        }
    }

    // --- results -----------------------------------------------------------

    /// Current value of an actuator register (all zero once halted).
    pub fn output(&self, device: usize) -> &[u8] {
        &self.outputs[device]
    }
    /// Packets sent during the last `step`.
    pub fn sent(&self, device: usize) -> &[Vec<u8>] {
        &self.tx[device]
    }
    /// Latest value of a latest-value topic and the tick it was published on.
    pub fn latest(&self, topic: usize) -> Option<(u64, &[u8])> {
        let s = self.io.latest.get(topic)?;
        (s.stamp != NO_STAMP).then_some((s.stamp, s.data.as_slice()))
    }
    pub fn faults(&self) -> &[Fault] {
        &self.faults
    }
    pub fn drain_faults(&mut self) -> alloc::vec::Drain<'_, Fault> {
        self.faults.drain(..)
    }
    pub fn fault_count(&self) -> u64 {
        self.fault_count
    }
    /// Log lines written during the last `step`.
    pub fn logs(&self) -> &[LogLine] {
        &self.io.logs
    }
    pub fn stats(&self, program: usize) -> ProgramStats {
        let p = &self.progs[program];
        let mut s = p.stats;
        if let Some(inst) = &p.inst {
            s.running = true;
            s.memory_bytes = inst.store.data().memory.map_or(0, |m| m.data_size(&inst.store)) as u32;
        }
        s
    }

    /// Fingerprint of everything that can influence future behaviour.
    /// With `deep`, includes every program's whole linear memory; without,
    /// program state is covered indirectly through fuel use and outputs.
    pub fn hash_into(&self, h: &mut Hasher, deep: bool) {
        h.u64(self.io.tick);
        h.u64(self.halted as u64);
        h.u64(self.fault_count);
        for s in &self.io.latest {
            h.u64(s.stamp);
            h.bytes(&s.data);
        }
        for d in &self.io.dev_in {
            h.bytes(d);
        }
        for o in &self.outputs {
            h.bytes(o);
        }
        for t in &self.tx {
            h.u64(t.len() as u64);
            for p in t {
                h.bytes(p);
            }
        }
        for p in &self.progs {
            h.u64(p.stats.activations);
            h.u64(p.stats.fuel_total);
            h.u64(p.stats.faults as u64);
            let Some(inst) = &p.inst else {
                h.u64(0);
                continue;
            };
            let ctx = inst.store.data();
            h.u64(ctx.rng);
            for q in ctx.queues.iter().chain(&ctx.rx).flatten() {
                q.hash(h);
            }
            if deep {
                if let Some(m) = ctx.memory {
                    h.bytes(m.data(&inst.store));
                }
            }
        }
    }

    pub fn hash(&self, deep: bool) -> u64 {
        let mut h = Hasher::new();
        self.hash_into(&mut h, deep);
        h.finish()
    }

    // --- record / replay ---------------------------------------------------

    /// Start logging every latched input, so the run can be replayed
    /// elsewhere with [`replay`].
    pub fn start_recording(&mut self) {
        self.recording = Some(Vec::new());
    }
    pub fn take_recording(&mut self) -> Option<Vec<u8>> {
        self.recording.take()
    }
    fn record(&mut self, op: u8, index: usize, data: &[u8]) {
        if let Some(log) = &mut self.recording {
            log.push(op);
            log.extend_from_slice(&(index as u16).to_le_bytes());
            log.extend_from_slice(&(data.len() as u32).to_le_bytes());
            log.extend_from_slice(data);
        }
    }
}

const REC_INPUT: u8 = 1;
const REC_RX: u8 = 2;
const REC_NATIVE: u8 = 3;
const REC_STEP: u8 = 4;

/// Feed a recorded input log to a freshly created machine. `after_step` is
/// called after every tick. Returns `false` if the log is malformed.
pub fn replay(machine: &mut Machine, mut log: &[u8], mut after_step: impl FnMut(&Machine)) -> bool {
    while !log.is_empty() {
        if log.len() < 7 {
            return false;
        }
        let op = log[0];
        let index = u16::from_le_bytes([log[1], log[2]]) as usize;
        let len = u32::from_le_bytes([log[3], log[4], log[5], log[6]]) as usize;
        if log.len() < 7 + len {
            return false;
        }
        let data = &log[7..7 + len];
        log = &log[7 + len..];
        match op {
            REC_INPUT => machine.set_input(index, data),
            REC_RX => machine.push_rx(index, data),
            REC_NATIVE => {
                machine.native_publish(index, data);
            }
            REC_STEP => {
                machine.step();
                after_step(machine);
            }
            _ => return false,
        }
    }
    true
}
