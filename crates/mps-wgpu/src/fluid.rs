//! The fluid pair stage on a wgpu device.
//!
//! This is the `gpu` half of the SPH pipeline, moved out of the engine: the host
//! builds the grid, reorders the cloud into cell-slot order, plans the bucket
//! reservation and runs the integration epilogue; the device runs the three
//! passes that cost the time - `gather`, `density` and `force` - over the SoA
//! buffers the host hands over.
//!
//! # Why the split is exactly there
//!
//! Everything the passes need is a flat array plus an index table, which is what
//! a storage buffer is good at. The bookkeeping that wants random access and
//! allocation (hashing particles into cells, prefix sums, the epilogue) stays on
//! the host, where it is a few microseconds and stays deterministic.
//!
//! # Determinism
//!
//! Three properties of the host-provided input make the device result
//! reproducible, which is unusual for a GPU SPH kernel:
//!
//! * no atomics - each particle owns the slot range `offsets[i]..offsets[i+1]`
//!   reserved by the host prefix sum, so every lane knows its write target;
//! * a canonical order - the gather sorts its bucket ascending by neighbour slot,
//!   exactly like the CPU list, so every accumulation happens in the same order;
//! * one particle per invocation, so a neighbour never has two concurrent writers.
//!
//! Bit-exactness with the CPU path is *not* claimed: a driver may contract
//! `a * b + c` into an FMA. The parity tests compare the backends within a
//! relative tolerance.

use mps_gpu_abi as abi;

use crate::device::{self, Buffer, Runtime};
use crate::fluid_kernel as kernel;

/// The three compute pipelines plus the layouts their bind groups follow.
struct Pipelines {
    gather: wgpu::ComputePipeline,
    density: wgpu::ComputePipeline,
    force: wgpu::ComputePipeline,
    gather_layout: wgpu::BindGroupLayout,
    density_layout: wgpu::BindGroupLayout,
    force_layout: wgpu::BindGroupLayout,
}

impl Pipelines {
    /// Build the three pipelines, once per device.
    fn new(device: &wgpu::Device) -> Self {
        /// A layout from a `slots` list: binding 0 is the uniform parameter
        /// block, every other binding is storage with the given read-only flag.
        fn layout(device: &wgpu::Device, label: &str, slots: &[bool]) -> wgpu::BindGroupLayout {
            let entries: Vec<wgpu::BindGroupLayoutEntry> = (0..slots.len())
                .map(|binding| {
                    if binding == 0 {
                        device::uniform_entry(0)
                    } else {
                        device::storage_entry(binding as u32, slots[binding])
                    }
                })
                .collect();
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some(label),
                entries: &entries,
            })
        }

        /// A compute pipeline whose entry point is `main`.
        fn pipeline(
            device: &wgpu::Device,
            label: &str,
            source: &str,
            layout: &wgpu::BindGroupLayout,
        ) -> wgpu::ComputePipeline {
            let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some(label),
                source: wgpu::ShaderSource::Wgsl(source.into()),
            });
            let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some(label),
                bind_group_layouts: &[Some(layout)],
                immediate_size: 0,
            });
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(label),
                layout: Some(&pipeline_layout),
                module: &module,
                entry_point: Some("main"),
                compilation_options: Default::default(),
                cache: None,
            })
        }

        // One boolean per binding after the uniform: `true` means read-only.
        let gather_layout = layout(
            device,
            "particle gather layout",
            &[false, true, true, true, false, true, false],
        );
        let density_layout = layout(
            device,
            "particle density layout",
            &[false, true, true, true, false, true],
        );
        let force_layout = layout(
            device,
            "particle force layout",
            &[false, true, true, true, true, true, true, false],
        );

        let gather = pipeline(
            device,
            "particle gather",
            kernel::GATHER_WGSL,
            &gather_layout,
        );
        let density = pipeline(
            device,
            "particle density",
            kernel::DENSITY_WGSL,
            &density_layout,
        );
        let force = pipeline(device, "particle force", kernel::FORCE_WGSL, &force_layout);
        Self {
            gather,
            density,
            force,
            gather_layout,
            density_layout,
            force_layout,
        }
    }
}

/// The fluid device: the pipelines plus the buffers a step needs.
pub struct FluidDevice {
    runtime: Runtime,
    pipelines: Pipelines,
    params: Buffer,
    pos_mass: Buffer,
    vel: Buffer,
    rho_pres: Buffer,
    cells: Buffer,
    offsets: Buffer,
    neighbors: Buffer,
    bucket_len: Buffer,
    out: Buffer,
    cell_starts: Buffer,
    staging_a: Buffer,
    staging_b: Buffer,
    /// Host scratch for the per-step bucket-length zero fill.
    zeros: Vec<u32>,
}

impl FluidDevice {
    /// Build the pipelines on a device that was already probed.
    ///
    /// The probe is the expensive half (driver load, adapter enumeration), and
    /// the handle builds this stage eagerly so it can describe the adapter
    /// without opening a second one.
    pub fn with_runtime(runtime: Runtime) -> Self {
        let device = &runtime.device;
        let pipelines = Pipelines::new(device);
        Self {
            pipelines,
            params: Buffer::new(
                device,
                "particle params",
                wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                core::mem::size_of::<abi::MpsKernelParamsV1>() as u64,
            ),
            pos_mass: Buffer::new(device, "particle pos/mass", device::STORAGE, 4),
            vel: Buffer::new(device, "particle vel", device::STORAGE, 4),
            rho_pres: Buffer::new(device, "particle rho/pressure", device::STORAGE, 4),
            cells: Buffer::new(device, "particle neighbour cells", device::STORAGE, 4),
            offsets: Buffer::new(device, "particle bucket offsets", device::STORAGE, 4),
            neighbors: Buffer::new(device, "particle neighbour buckets", device::STORAGE, 4),
            bucket_len: Buffer::new(device, "particle bucket lengths", device::STORAGE, 4),
            out: Buffer::new(device, "particle pair accumulators", device::STORAGE, 4),
            cell_starts: Buffer::new(device, "cell starts", device::STORAGE, 4),
            staging_a: Buffer::new(device, "particle readback a", device::STAGING, 4),
            staging_b: Buffer::new(device, "particle readback b", device::STAGING, 4),
            zeros: Vec::new(),
            runtime,
        }
    }

    /// Run the pair stage over the host's already ordered cloud.
    ///
    /// # Safety
    ///
    /// `step` and `out` must be pointer-valid with the buffers they describe, and
    /// every range must stay alive and distinct for the whole call.
    pub unsafe fn step(
        &mut self,
        step: &abi::MpsFluidStepV1,
        out: &abi::MpsFluidOutV1,
    ) -> Result<(), device::Status> {
        let n = step.count as usize;
        if n == 0 {
            return Ok(());
        }
        if step.cells_stride != abi::CELLS_STRIDE {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                format!(
                    "cells_stride is {} but the kernels take {}",
                    step.cells_stride,
                    abi::CELLS_STRIDE
                ),
            ));
        }
        if step.pos_mass.is_null()
            || step.vel.is_null()
            || step.cells.is_null()
            || step.offsets.is_null()
            || step.cell_starts.is_null()
            || out.rho_pres.is_null()
            || out.acc.is_null()
        {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                "a required buffer is null".into(),
            ));
        }

        let pos_mass = unsafe { device::floats(step.pos_mass, n * 4) };
        let vel = unsafe { device::floats(step.vel, n * 4) };
        let cells = unsafe { device::words(step.cells, n * abi::CELLS_STRIDE as usize) };
        let offsets = unsafe { device::words(step.offsets, n + 1) };
        let cell_count = step.cell_count as usize;
        let cell_starts = unsafe { device::words(step.cell_starts, cell_count + 1) };
        let bucket_total = step.bucket_total.max(1) as usize;

        let device = &self.runtime.device;
        let queue = &self.runtime.queue;

        // 鈹€鈹€ Grow, then upload 鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€
        self.pos_mass.ensure(
            device,
            "particle pos/mass",
            device::STORAGE,
            (n * 16) as u64,
        );
        self.vel
            .ensure(device, "particle vel", device::STORAGE, (n * 16) as u64);
        self.rho_pres.ensure(
            device,
            "particle rho/pressure",
            device::STORAGE,
            (n * 16) as u64,
        );
        self.cells.ensure(
            device,
            "particle neighbour cells",
            device::STORAGE,
            (cells.len() * 4) as u64,
        );
        self.offsets.ensure(
            device,
            "particle bucket offsets",
            device::STORAGE,
            ((n + 1) * 4) as u64,
        );
        self.neighbors.ensure(
            device,
            "particle neighbour buckets",
            device::STORAGE,
            (bucket_total * 4) as u64,
        );
        self.bucket_len.ensure(
            device,
            "particle bucket lengths",
            device::STORAGE,
            (n * 4) as u64,
        );
        self.out.ensure(
            device,
            "particle pair accumulators",
            device::STORAGE,
            (n * kernel::OUT_STRIDE * 16) as u64,
        );
        self.cell_starts.ensure(
            device,
            "cell starts",
            device::STORAGE,
            ((cell_count + 1) * 4) as u64,
        );

        queue.write_buffer(&self.pos_mass.buffer, 0, bytemuck::cast_slice(pos_mass));
        queue.write_buffer(&self.vel.buffer, 0, bytemuck::cast_slice(vel));
        queue.write_buffer(&self.cells.buffer, 0, bytemuck::cast_slice(cells));
        queue.write_buffer(&self.offsets.buffer, 0, bytemuck::cast_slice(offsets));
        queue.write_buffer(
            &self.cell_starts.buffer,
            0,
            bytemuck::cast_slice(cell_starts),
        );
        // A stale length would make the read passes walk another step's bucket, so
        // the array is cleared every step; the gather overwrites what it uses.
        self.zeros.clear();
        self.zeros.resize(n, 0);
        queue.write_buffer(
            &self.bucket_len.buffer,
            0,
            bytemuck::cast_slice(&self.zeros),
        );
        let mut params = step.params;
        params.count = step.count;
        queue.write_buffer(&self.params.buffer, 0, bytemuck::bytes_of(&params));

        // 鈹€鈹€ Bind groups and dispatches 鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€
        let uniform = self.params.binding();
        let gather_bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("particle gather bind group"),
            layout: &self.pipelines.gather_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: uniform.clone(),
                },
                device::bind(1, &self.pos_mass),
                device::bind(2, &self.cells),
                device::bind(3, &self.offsets),
                device::bind(4, &self.neighbors),
                device::bind(5, &self.cell_starts),
                device::bind(6, &self.bucket_len),
            ],
        });
        let density_bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("particle density bind group"),
            layout: &self.pipelines.density_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: uniform.clone(),
                },
                device::bind(1, &self.pos_mass),
                device::bind(2, &self.offsets),
                device::bind(3, &self.neighbors),
                device::bind(4, &self.rho_pres),
                device::bind(5, &self.bucket_len),
            ],
        });
        let force_bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("particle force bind group"),
            layout: &self.pipelines.force_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: uniform,
                },
                device::bind(1, &self.pos_mass),
                device::bind(2, &self.vel),
                device::bind(3, &self.rho_pres),
                device::bind(4, &self.offsets),
                device::bind(5, &self.neighbors),
                device::bind(6, &self.bucket_len),
                device::bind(7, &self.out),
            ],
        });

        let groups = (n as u32).div_ceil(device::WORKGROUP_SIZE);
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("particle pipeline"),
        });
        {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("particle gather"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&self.pipelines.gather);
            pass.set_bind_group(0, &gather_bind, &[]);
            pass.dispatch_workgroups(groups, 1, 1);
        }
        {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("particle density"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&self.pipelines.density);
            pass.set_bind_group(0, &density_bind, &[]);
            pass.dispatch_workgroups(groups, 1, 1);
        }
        {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("particle force"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&self.pipelines.force);
            pass.set_bind_group(0, &force_bind, &[]);
            pass.dispatch_workgroups(groups, 1, 1);
        }

        // 鈹€鈹€ Read back rho/pressure and the pair accumulators 鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€
        let rho_bytes = (n * 16) as u64;
        let out_bytes = (n * kernel::OUT_STRIDE * 16) as u64;
        self.staging_a
            .ensure(device, "particle readback a", device::STAGING, rho_bytes);
        self.staging_b
            .ensure(device, "particle readback b", device::STAGING, out_bytes);
        encoder.copy_buffer_to_buffer(
            &self.rho_pres.buffer,
            0,
            &self.staging_a.buffer,
            0,
            rho_bytes,
        );
        encoder.copy_buffer_to_buffer(&self.out.buffer, 0, &self.staging_b.buffer, 0, out_bytes);
        queue.submit(Some(encoder.finish()));

        let rho_map = device::read_back(&self.runtime, &self.staging_a, rho_bytes)?;
        let out_map = device::read_back(&self.runtime, &self.staging_b, out_bytes)?;

        // 鈹€鈹€ Hand the caller its bytes back 鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€鈹€
        let rho_src: &[f32] = bytemuck::cast_slice(&rho_map);
        let acc_src: &[f32] = bytemuck::cast_slice(&out_map);
        let rho_dst = unsafe { device::floats_mut(out.rho_pres, n * 4) };
        let acc_dst = unsafe { device::floats_mut(out.acc, n * 12) };
        rho_dst.copy_from_slice(rho_src);
        acc_dst.copy_from_slice(acc_src);
        Ok(())
    }
}
