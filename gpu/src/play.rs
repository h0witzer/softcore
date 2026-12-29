//! Plays a [`Card`] with wgpu.
use crate::*;

pub struct Solver {
    pub card: Card, device: wgpu::Device, queue: wgpu::Queue, buffers: Vec<wgpu::Buffer>, back: wgpu::Buffer, group: wgpu::BindGroup, pipes: Vec<wgpu::ComputePipeline>, clock: Option<Clock>,
}
/// How long the card takes for each kind of work, for tuning; only where the card can say so.
struct Clock { set: wgpu::QuerySet, raw: wgpu::Buffer, back: wgpu::Buffer, names: Vec<usize> }
const TICKS: u32 = 4096;

impl Solver {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, scene: &Scene, net: &[u8], set: Settings) -> Solver {
        use wgpu::{BufferBindingType as Ty, BufferUsages as U}; let card = Card::new(scene, net, set, device.features().contains(wgpu::Features::SHADER_F16), device.limits().max_compute_workgroup_storage_size as usize);
        let make = |name: &str, size: usize, usage: U| device.create_buffer(&wgpu::BufferDescriptor { label: Some(name), size: size.max(16) as u64, usage, mapped_at_creation: false });
        let buffers: Vec<wgpu::Buffer> = card.start.iter().zip(BUFFERS).enumerate().map(|(i, ((size, bytes), name))| {
            let b = make(name, *size, U::COPY_DST | match i { 0 => U::UNIFORM, 1 | 6 => U::STORAGE | U::COPY_SRC, _ => U::STORAGE }); if !bytes.is_empty() { queue.write_buffer(&b, 0, bytes); } b
        }).collect();
        let back = make("back", card.back().iter().sum(), U::MAP_READ | U::COPY_DST);
        let kind = |i: usize| if i == 0 { Ty::Uniform } else { Ty::Storage { read_only: FIXED.contains(&i) } };
        let l = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: None, entries: &(0..buffers.len()).map(|i| wgpu::BindGroupLayoutEntry { binding: i as u32, visibility: wgpu::ShaderStages::COMPUTE, ty: wgpu::BindingType::Buffer { ty: kind(i), has_dynamic_offset: false, min_binding_size: None }, count: None }).collect::<Vec<_>>() });
        let group = device.create_bind_group(&wgpu::BindGroupDescriptor { label: None, layout: &l, entries: &buffers.iter().enumerate().map(|(i, b)| wgpu::BindGroupEntry { binding: i as u32, resource: b.as_entire_binding() }).collect::<Vec<_>>() });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&l)], immediate_size: 0 });
        let code = device.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("nedo"), source: wgpu::ShaderSource::Wgsl(card.shader.as_str().into()) });
        let pipes = STEPS.iter().map(|name| device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor { label: Some(name), layout: Some(&layout), module: &code, entry_point: Some(name), compilation_options: wgpu::PipelineCompilationOptions { constants: &[], zero_initialize_workgroup_memory: false }, cache: None })).collect();
        Solver { card, device: device.clone(), queue: queue.clone(), buffers, back, group, pipes, clock: None }
    }

    /// Runs so many steps; see [`Card::writes`].
    pub fn run(&mut self, steps: u32, pose: impl Fn(u32, usize) -> ([f32; 4], P)) {
        for w in self.card.writes(steps, pose) { self.queue.write_buffer(&self.buffers[w.buffer], w.at, &w.bytes); }
        let mut e = self.device.create_command_encoder(&Default::default());
        {
            let mut c = e.begin_compute_pass(&Default::default()); c.set_bind_group(0, &self.group, &[]); let mut last = usize::MAX;
            let clock = &mut self.clock; if let Some(q) = clock { q.names.clear(); c.write_timestamp(&q.set, 0); }
            for j in self.card.jobs(steps) {
                if last != j.what { c.set_pipeline(&self.pipes[j.what]); last = j.what; }
                c.dispatch_workgroups(j.groups, 1, 1);
                if let Some(q) = clock { if q.names.len() + 1 < TICKS as usize { q.names.push(j.what); c.write_timestamp(&q.set, q.names.len() as u32); } }
            }
        }
        if let Some(q) = &self.clock { e.resolve_query_set(&q.set, 0..q.names.len() as u32 + 1, &q.raw, 0); e.copy_buffer_to_buffer(&q.raw, 0, &q.back, 0, q.raw.size()); }
        let [state, counts] = self.card.back().map(|b| b as u64); e.copy_buffer_to_buffer(&self.buffers[1], 0, &self.back, 0, state); e.copy_buffer_to_buffer(&self.buffers[6], 0, &self.back, state, counts); self.queue.submit([e.finish()]);
    }
    /// Where every point is after the last run; see [`Card::places`].
    pub fn read(&mut self) -> (Vec<P>, [u32; 3]) {
        self.back.map_async(wgpu::MapMode::Read, .., |r| r.unwrap()); self.device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
        let out = self.card.places(bytemuck::cast_slice(&self.back.get_mapped_range(..).unwrap())); self.back.unmap(); out
    }
    /// From the next run on, take the time of everything. Needs [`FINE_TIMES`].
    pub fn watch(&mut self) {
        let make = |usage| self.device.create_buffer(&wgpu::BufferDescriptor { label: Some("clock"), size: 8 * TICKS as u64, usage, mapped_at_creation: false });
        self.clock = Some(Clock { set: self.device.create_query_set(&wgpu::QuerySetDescriptor { label: None, ty: wgpu::QueryType::Timestamp, count: TICKS }), raw: make(wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC), back: make(wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST), names: vec![] });
    }
    /// What the last run spent on what, in milliseconds, the most first.
    pub fn times(&self) -> Vec<(&'static str, f64)> {
        let q = self.clock.as_ref().unwrap(); q.back.map_async(wgpu::MapMode::Read, .., |r| r.unwrap()); self.device.poll(wgpu::PollType::wait_indefinitely()).unwrap(); let mut out: Vec<(&str, f64)> = STEPS.iter().map(|s| (*s, 0.0)).collect();
        { let v = q.back.get_mapped_range(..).unwrap(); let c: &[u64] = bytemuck::cast_slice(&v); for (i, k) in q.names.iter().enumerate() { out[*k].1 += c[i + 1].saturating_sub(c[i]) as f64 * self.queue.get_timestamp_period() as f64 * 1e-6; } }
        q.back.unmap(); out.retain(|t| t.1 > 0.0); out.sort_by(|a, b| b.1.total_cmp(&a.1)); out
    }
}

/// What a card must be able to do for [`Solver::watch`].
pub const FINE_TIMES: wgpu::Features = wgpu::Features::TIMESTAMP_QUERY.union(wgpu::Features::TIMESTAMP_QUERY_INSIDE_ENCODERS).union(wgpu::Features::TIMESTAMP_QUERY_INSIDE_PASSES);
/// A card to run on.
pub fn open() -> (wgpu::Device, wgpu::Queue) {
    let i = wgpu::Instance::default(); let a = pollster::block_on(i.request_adapter(&wgpu::RequestAdapterOptions { power_preference: wgpu::PowerPreference::HighPerformance, ..Default::default() })).expect("a graphics card");
    pollster::block_on(a.request_device(&wgpu::DeviceDescriptor { label: Some("softcore"), required_features: a.features() & (FINE_TIMES | wgpu::Features::SHADER_F16), required_limits: wgpu::Limits { max_compute_workgroup_storage_size: a.limits().max_compute_workgroup_storage_size, ..Default::default() }, ..Default::default() })).expect("the card opens")
}
