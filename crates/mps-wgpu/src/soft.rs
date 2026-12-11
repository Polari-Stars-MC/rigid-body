//! The soft-body strain limiter on a wgpu device.
//!
//! The pass structure mirrors the CPU reference exactly: one dispatch measures
//! every edge from a frozen position snapshot (Jacobi, so the sweep order does not
//! matter), the next reduces each particle's incident edges in incidence order and
//! moves it. Positions stay on the device between iterations, and one read-back
//! happens at the end, so a limiter with three iterations is still two copies.
//!
//! The host owns everything around it: it decides whether the limit applies, packs
//! the arrays, and scatters the projected positions back into the bodies.

use mps_gpu_abi as abi;

use crate::device::{self, Buffer, Runtime};
use crate::soft_kernel as kernel;

/// Words per particle on the device (`vec4`, the fourth lane unused).
const POSITION_STRIDE: usize = 4;

/// The soft device: two pipelines plus the buffers a projection needs.
pub struct SoftDevice {
    /// The device this stage runs on: a clone of the one the probe opened, not
    /// a second device.
    runtime: Runtime,
    measure_edges: wgpu::ComputePipeline,
    project_particles: wgpu::ComputePipeline,
    layout: wgpu::BindGroupLayout,
    bind_group: Option<wgpu::BindGroup>,
    params: Buffer,
    positions: Buffer,
    inv_mass: Buffer,
    edge_ends: Buffer,
    edge_rest: Buffer,
    incidence_starts: Buffer,
    incidence_entries: Buffer,
    edge_dir: Buffer,
    edge_excess: Buffer,
    staging: Buffer,
}

impl SoftDevice {
    /// Build the stage on the device the process already runs on.
    ///
    /// The device is the one [`device::shared`] answers - the adapter the probe
    /// described - so the limiter never opens a second one.
    pub fn create(policy: &abi::MpsGpuPolicyV1) -> Result<Self, device::Status> {
        let runtime = device::shared(policy)?;
        let info = runtime.info;
        // The kernels compute in `f32`; a device that reports anything else
        // cannot run them.
        if info.precision != 0 {
            return Err((
                abi::STATUS_PRECISION_MISMATCH,
                "the device does not compute in f32".into(),
            ));
        }

        let device = &runtime.device;
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("soft strain limiter"),
            source: wgpu::ShaderSource::Wgsl(kernel::SOURCE.into()),
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("soft strain limiter"),
            entries: &[
                device::uniform_entry(0),
                // positions: read-write.
                device::storage_entry(1, false),
                // inverse masses, edge ends, rest lengths, incidence: read-only.
                device::storage_entry(2, true),
                device::storage_entry(3, true),
                device::storage_entry(4, true),
                device::storage_entry(5, true),
                device::storage_entry(6, true),
                // edge direction and excess: device scratch, read-write.
                device::storage_entry(7, false),
                device::storage_entry(8, false),
            ],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("soft strain limiter"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let build = |entry: &str| {
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(entry),
                layout: Some(&pipeline_layout),
                module: &module,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                cache: None,
            })
        };
        let measure_edges = build("measure_edges");
        let project_particles = build("project_particles");

        Ok(Self {
            measure_edges,
            project_particles,
            layout,
            bind_group: None,
            params: Buffer::new(
                device,
                "soft strain limiter params",
                wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                16,
            ),
            positions: Buffer::new(device, "soft positions", device::STORAGE, 64),
            inv_mass: Buffer::new(device, "soft inverse masses", device::STORAGE, 64),
            edge_ends: Buffer::new(device, "soft edge ends", device::STORAGE, 64),
            edge_rest: Buffer::new(device, "soft rest lengths", device::STORAGE, 64),
            incidence_starts: Buffer::new(device, "soft incidence starts", device::STORAGE, 64),
            incidence_entries: Buffer::new(device, "soft incidence edges", device::STORAGE, 64),
            edge_dir: Buffer::new(device, "soft edge directions", device::STORAGE, 64),
            edge_excess: Buffer::new(device, "soft edge excesses", device::STORAGE, 64),
            staging: Buffer::new(device, "soft readback", device::STAGING, 64),
            runtime,
        })
    }

    /// Run `iterations` Jacobi strain-limit sweeps and write the projected
    /// positions into `out`.
    ///
    /// # Safety
    ///
    /// The step's pointers and the output pointer must be valid for the call.
    pub unsafe fn step(
        &mut self,
        step: &abi::MpsSoftStepV1,
        out: &abi::MpsSoftOutV1,
    ) -> Result<(), device::Status> {
        let particles = step.particle_count as usize;
        let edges = step.edge_count as usize;
        if particles == 0 || edges == 0 || step.iterations == 0 {
            // Nothing to project: copy the input positions through, so the caller
            // always reads a defined result.
            if !out.positions.is_null() && !step.positions.is_null() && particles > 0 {
                let src = unsafe { device::floats(step.positions, particles * POSITION_STRIDE) };
                let dst = unsafe { device::floats_mut(out.positions, particles * POSITION_STRIDE) };
                dst.copy_from_slice(src);
            }
            return Ok(());
        }
        if step.positions.is_null()
            || step.inv_mass.is_null()
            || step.edge_ends.is_null()
            || step.edge_rest.is_null()
            || step.incidence_starts.is_null()
            || step.incidence_entries.is_null()
            || out.positions.is_null()
        {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                "a required buffer is null".into(),
            ));
        }

        let positions = unsafe { device::floats(step.positions, particles * POSITION_STRIDE) };
        let inv_mass = unsafe { device::floats(step.inv_mass, particles) };
        let edge_ends = unsafe { device::words(step.edge_ends, edges * 2) };
        let edge_rest = unsafe { device::floats(step.edge_rest, edges) };
        let incidence_starts = unsafe { device::words(step.incidence_starts, particles + 1) };
        let incidence_entries =
            unsafe { device::words(step.incidence_entries, step.incidence_count as usize) };

        let device = &self.runtime.device;
        let queue = &self.runtime.queue;

        let position_bytes = (particles * POSITION_STRIDE * 4) as u64;
        let inv_mass_bytes = (particles * 4) as u64;
        let edge_bytes = (edges * 8) as u64;
        let rest_bytes = (edges * 4) as u64;
        let starts_bytes = ((particles + 1) * 4) as u64;
        let incidence_bytes = (incidence_entries.len() * 4) as u64;
        // `edge_dir` is `array<vec4<f32>>`: sixteen bytes per edge, not eight.
        let direction_bytes = (edges * 16) as u64;
        let excess_bytes = (edges * 4) as u64;

        let mut reallocated = false;
        reallocated |=
            self.positions
                .ensure(device, "soft positions", device::STORAGE, position_bytes);
        reallocated |= self.inv_mass.ensure(
            device,
            "soft inverse masses",
            device::STORAGE,
            inv_mass_bytes,
        );
        reallocated |= self
            .edge_ends
            .ensure(device, "soft edge ends", device::STORAGE, edge_bytes);
        reallocated |=
            self.edge_rest
                .ensure(device, "soft rest lengths", device::STORAGE, rest_bytes);
        reallocated |= self.incidence_starts.ensure(
            device,
            "soft incidence starts",
            device::STORAGE,
            starts_bytes,
        );
        reallocated |= self.incidence_entries.ensure(
            device,
            "soft incidence edges",
            device::STORAGE,
            incidence_bytes,
        );
        reallocated |= self.edge_dir.ensure(
            device,
            "soft edge directions",
            device::STORAGE,
            direction_bytes,
        );
        reallocated |=
            self.edge_excess
                .ensure(device, "soft edge excesses", device::STORAGE, excess_bytes);
        if self
            .staging
            .ensure(device, "soft readback", device::STAGING, position_bytes)
        {
            reallocated = true;
        }

        if reallocated || self.bind_group.is_none() {
            self.bind_group = Some(device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("soft strain limiter"),
                layout: &self.layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: self.params.binding(),
                    },
                    device::bind(1, &self.positions),
                    device::bind(2, &self.inv_mass),
                    device::bind(3, &self.edge_ends),
                    device::bind(4, &self.edge_rest),
                    device::bind(5, &self.incidence_starts),
                    device::bind(6, &self.incidence_entries),
                    device::bind(7, &self.edge_dir),
                    device::bind(8, &self.edge_excess),
                ],
            }));
        }

        let params: [u32; 4] = [
            step.edge_count,
            step.particle_count,
            step.omega.to_bits(),
            step.limit.to_bits(),
        ];
        queue.write_buffer(&self.params.buffer, 0, bytemuck::cast_slice(&params));
        queue.write_buffer(&self.positions.buffer, 0, bytemuck::cast_slice(positions));
        queue.write_buffer(&self.inv_mass.buffer, 0, bytemuck::cast_slice(inv_mass));
        queue.write_buffer(&self.edge_ends.buffer, 0, bytemuck::cast_slice(edge_ends));
        queue.write_buffer(&self.edge_rest.buffer, 0, bytemuck::cast_slice(edge_rest));
        queue.write_buffer(
            &self.incidence_starts.buffer,
            0,
            bytemuck::cast_slice(incidence_starts),
        );
        if incidence_bytes > 0 {
            queue.write_buffer(
                &self.incidence_entries.buffer,
                0,
                bytemuck::cast_slice(incidence_entries),
            );
        }

        let bind_group = self.bind_group.as_ref().ok_or((
            abi::STATUS_DEVICE_LOST,
            "the soft bind group is missing".to_string(),
        ))?;
        let edge_groups = (edges as u32).div_ceil(device::WORKGROUP_SIZE);
        let particle_groups = (particles as u32).div_ceil(device::WORKGROUP_SIZE);
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("soft strain limiter"),
        });
        {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("soft strain limiter"),
                timestamp_writes: None,
            });
            pass.set_bind_group(0, bind_group, &[]);
            for _ in 0..step.iterations {
                pass.set_pipeline(&self.measure_edges);
                pass.dispatch_workgroups(edge_groups, 1, 1);
                pass.set_pipeline(&self.project_particles);
                pass.dispatch_workgroups(particle_groups, 1, 1);
            }
        }
        encoder.copy_buffer_to_buffer(
            &self.positions.buffer,
            0,
            &self.staging.buffer,
            0,
            position_bytes,
        );
        queue.submit(Some(encoder.finish()));

        let data = device::read_back(&self.runtime, &self.staging, position_bytes)?;
        let src: &[f32] = bytemuck::cast_slice(&data);
        let dst = unsafe { device::floats_mut(out.positions, particles * POSITION_STRIDE) };
        dst.copy_from_slice(&src[..particles * POSITION_STRIDE]);
        Ok(())
    }
}
