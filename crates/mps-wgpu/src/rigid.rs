//! The rigid-body contact relaxation on a wgpu device.
//!
//! One Jacobi sweep is two dispatches: `solve_points` computes one impulse delta
//! per contact point from the frozen velocity snapshot and clamps the accumulated
//! impulse at zero (a contact can push a pair apart but never pull it together, so
//! the sweep cannot inject energy), then `scatter_bodies` reduces every point's
//! delta onto its bodies in CSR order. That order is fixed by the host packing,
//! which is what makes the float sum - and therefore the result - deterministic.
//!
//! Velocities stay on the device between iterations and one read-back happens at
//! the end, so an eight-iteration relaxation is still one copy each way.

use mps_gpu_abi as abi;

use crate::device::{self, Buffer, Runtime};
use crate::rigid_kernel as kernel;

/// The rigid device: two pipelines plus the buffers a relaxation needs.
pub struct RigidDevice {
    /// The device this stage runs on: a clone of the one the probe opened, not
    /// a second device.
    runtime: Runtime,
    solve_points: wgpu::ComputePipeline,
    scatter_bodies: wgpu::ComputePipeline,
    layout: wgpu::BindGroupLayout,
    bind_group: Option<wgpu::BindGroup>,
    params: Buffer,
    body_data: Buffer,
    point_geo: Buffer,
    point_ids: Buffer,
    point_impulse: Buffer,
    csr_offsets: Buffer,
    csr_entries: Buffer,
    staging: Buffer,
    /// Host scratch: the per-call zero fill of `point_impulse`.
    zeros: Vec<f32>,
}

impl RigidDevice {
    /// Build the stage on the device the process already runs on.
    ///
    /// The device is the one [`device::shared`] answers - the adapter the probe
    /// described - so the relaxation never opens a second one.
    pub fn create(policy: &abi::MpsGpuPolicyV1) -> Result<Self, device::Status> {
        let runtime = device::shared(policy)?;

        let device = &runtime.device;
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rigid contact relaxation"),
            source: wgpu::ShaderSource::Wgsl(kernel::SOURCE.into()),
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("rigid contact relaxation"),
            entries: &[
                device::uniform_entry(0),
                // body data: read-write (the scatter pass writes velocities back).
                device::storage_entry(1, false),
                // point geometry, point ids: read-only.
                device::storage_entry(2, true),
                device::storage_entry(3, true),
                // accumulated impulses: read-write, reset every call.
                device::storage_entry(4, false),
                // CSR offsets and entries: read-only.
                device::storage_entry(5, true),
                device::storage_entry(6, true),
            ],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("rigid contact relaxation"),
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
        let solve_points = build("solve_points");
        let scatter_bodies = build("scatter_bodies");

        Ok(Self {
            solve_points,
            scatter_bodies,
            layout,
            bind_group: None,
            params: Buffer::new(
                device,
                "rigid relaxation params",
                wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                16,
            ),
            body_data: Buffer::new(device, "rigid body data", device::STORAGE, 64),
            point_geo: Buffer::new(device, "rigid point geometry", device::STORAGE, 64),
            point_ids: Buffer::new(device, "rigid point ids", device::STORAGE, 64),
            point_impulse: Buffer::new(device, "rigid point impulses", device::STORAGE, 64),
            csr_offsets: Buffer::new(device, "rigid csr offsets", device::STORAGE, 64),
            csr_entries: Buffer::new(device, "rigid csr entries", device::STORAGE, 64),
            staging: Buffer::new(device, "rigid readback", device::STAGING, 64),
            zeros: Vec::new(),
            runtime,
        })
    }

    /// Run `iterations` Jacobi sweeps and write the relaxed velocities into `out`.
    ///
    /// # Safety
    ///
    /// The step's pointers and the output pointers must be valid for the call.
    pub unsafe fn step(
        &mut self,
        step: &abi::MpsRigidStepV1,
        out: &abi::MpsRigidOutV1,
    ) -> Result<(), device::Status> {
        let bodies = step.body_count as usize;
        let points = step.point_count as usize;
        if points == 0 || bodies == 0 || step.iterations == 0 {
            // Nothing to relax: copy the input velocities through, so the caller
            // always reads a defined result (the soft stage's rule).
            if bodies > 0
                && !step.body_rows.is_null()
                && !out.linear.is_null()
                && !out.angular.is_null()
            {
                let body_reals = kernel::BODY_STRIDE * 4;
                let src = unsafe { device::floats(step.body_rows, bodies * body_reals) };
                let linear = unsafe { device::floats_mut(out.linear, bodies * 4) };
                let angular = unsafe { device::floats_mut(out.angular, bodies * 4) };
                for body in 0..bodies {
                    let base = body * body_reals;
                    linear[body * 4..body * 4 + 3].copy_from_slice(&src[base..base + 3]);
                    linear[body * 4 + 3] = 0.0;
                    // The angular velocity sits in the second `vec4` row.
                    angular[body * 4..body * 4 + 3].copy_from_slice(&src[base + 4..base + 7]);
                    angular[body * 4 + 3] = 0.0;
                }
            }
            return Ok(());
        }
        if step.body_rows.is_null()
            || step.point_geo.is_null()
            || step.point_ids.is_null()
            || step.csr_offsets.is_null()
            || step.csr_entries.is_null()
            || out.linear.is_null()
            || out.angular.is_null()
        {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                "a required buffer is null".into(),
            ));
        }

        let body_rows = unsafe { device::floats(step.body_rows, bodies * 24) };
        let point_geo = unsafe { device::floats(step.point_geo, points * 16) };
        let point_ids = unsafe { device::words(step.point_ids, points * 2) };
        let csr_offsets = unsafe { device::words(step.csr_offsets, bodies + 1) };
        let csr_entries = unsafe { device::words(step.csr_entries, step.entry_count as usize * 2) };

        let device = &self.runtime.device;
        let queue = &self.runtime.queue;

        let body_bytes = (bodies * 24 * 4) as u64;
        let geo_bytes = (points * 16 * 4) as u64;
        let ids_bytes = (points * 2 * 4) as u64;
        let impulse_bytes = (points * 4 * 4) as u64;
        let offsets_bytes = ((bodies + 1) * 4) as u64;
        let entries_bytes = (csr_entries.len() * 4) as u64;

        let mut reallocated = false;
        reallocated |=
            self.body_data
                .ensure(device, "rigid body data", device::STORAGE, body_bytes);
        reallocated |=
            self.point_geo
                .ensure(device, "rigid point geometry", device::STORAGE, geo_bytes);
        reallocated |= self
            .point_ids
            .ensure(device, "rigid point ids", device::STORAGE, ids_bytes);
        reallocated |= self.point_impulse.ensure(
            device,
            "rigid point impulses",
            device::STORAGE,
            impulse_bytes,
        );
        reallocated |=
            self.csr_offsets
                .ensure(device, "rigid csr offsets", device::STORAGE, offsets_bytes);
        reallocated |=
            self.csr_entries
                .ensure(device, "rigid csr entries", device::STORAGE, entries_bytes);
        if self
            .staging
            .ensure(device, "rigid readback", device::STAGING, body_bytes)
        {
            reallocated = true;
        }

        if reallocated || self.bind_group.is_none() {
            self.bind_group = Some(device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("rigid contact relaxation"),
                layout: &self.layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: self.params.binding(),
                    },
                    device::bind(1, &self.body_data),
                    device::bind(2, &self.point_geo),
                    device::bind(3, &self.point_ids),
                    device::bind(4, &self.point_impulse),
                    device::bind(5, &self.csr_offsets),
                    device::bind(6, &self.csr_entries),
                ],
            }));
        }

        let params: [u32; 4] = [step.point_count, step.body_count, step.omega.to_bits(), 0];
        queue.write_buffer(&self.params.buffer, 0, bytemuck::cast_slice(&params));
        queue.write_buffer(&self.body_data.buffer, 0, bytemuck::cast_slice(body_rows));
        queue.write_buffer(&self.point_geo.buffer, 0, bytemuck::cast_slice(point_geo));
        queue.write_buffer(&self.point_ids.buffer, 0, bytemuck::cast_slice(point_ids));
        queue.write_buffer(
            &self.csr_offsets.buffer,
            0,
            bytemuck::cast_slice(csr_offsets),
        );
        if entries_bytes > 0 {
            queue.write_buffer(
                &self.csr_entries.buffer,
                0,
                bytemuck::cast_slice(csr_entries),
            );
        }
        // The accumulation starts from zero on every call: a relaxation run is a
        // fresh problem, not an increment on the previous one.
        self.zeros.clear();
        self.zeros.resize(points * 4, 0.0);
        queue.write_buffer(
            &self.point_impulse.buffer,
            0,
            bytemuck::cast_slice(&self.zeros),
        );

        let bind_group = self.bind_group.as_ref().ok_or((
            abi::STATUS_DEVICE_LOST,
            "the rigid bind group is missing".to_string(),
        ))?;
        let point_groups = (points as u32).div_ceil(device::WORKGROUP_SIZE);
        let body_groups = (bodies as u32).div_ceil(device::WORKGROUP_SIZE);
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("rigid contact relaxation"),
        });
        {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("rigid contact relaxation"),
                timestamp_writes: None,
            });
            pass.set_bind_group(0, bind_group, &[]);
            for _ in 0..step.iterations {
                pass.set_pipeline(&self.solve_points);
                pass.dispatch_workgroups(point_groups, 1, 1);
                pass.set_pipeline(&self.scatter_bodies);
                pass.dispatch_workgroups(body_groups, 1, 1);
            }
        }
        encoder.copy_buffer_to_buffer(
            &self.body_data.buffer,
            0,
            &self.staging.buffer,
            0,
            body_bytes,
        );
        queue.submit(Some(encoder.finish()));

        let data = device::read_back(&self.runtime, &self.staging, body_bytes)?;
        let words: &[f32] = bytemuck::cast_slice(&data);
        let linear = unsafe { device::floats_mut(out.linear, bodies * 4) };
        let angular = unsafe { device::floats_mut(out.angular, bodies * 4) };
        // `words` is the flat body data: `BODY_STRIDE` `vec4` rows - i.e.
        // `BODY_STRIDE * 4` reals - per body, so a body starts that many reals in.
        let body_reals = kernel::BODY_STRIDE * 4;
        for body in 0..bodies {
            let base = body * body_reals;
            linear[body * 4..body * 4 + 3].copy_from_slice(&words[base..base + 3]);
            linear[body * 4 + 3] = 0.0;
            // The angular velocity sits in the second `vec4` row.
            angular[body * 4..body * 4 + 3].copy_from_slice(&words[base + 4..base + 7]);
            angular[body * 4 + 3] = 0.0;
        }
        Ok(())
    }
}
