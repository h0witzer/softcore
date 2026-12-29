//! Which card this is and what it allows.
fn main() {
    let i = wgpu::Instance::default();
    for a in pollster::block_on(i.enumerate_adapters(wgpu::Backends::all())) {
        let (n, l, f) = (a.get_info(), a.limits(), a.features());
        println!("{} {:?} {:?}\n  storage buffers {} of {} MB, workgroup {} / {} bytes, dispatch {}\n  f16 {} subgroups {} ({}..{}) float atomics {} timestamps {}", n.name, n.backend, n.device_type, l.max_storage_buffers_per_shader_stage, l.max_storage_buffer_binding_size / 1_000_000, l.max_compute_invocations_per_workgroup, l.max_compute_workgroup_storage_size, l.max_compute_workgroups_per_dimension, f.contains(wgpu::Features::SHADER_F16), f.contains(wgpu::Features::SUBGROUP), n.subgroup_min_size, n.subgroup_max_size, f.contains(wgpu::Features::SHADER_FLOAT32_ATOMIC), f.contains(wgpu::Features::TIMESTAMP_QUERY));
    }
}
