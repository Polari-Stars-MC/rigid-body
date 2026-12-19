use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, never in an `rsx!` string literal:
// a literal inside `rsx!` is parsed as a format string, so the braces in C or
// Rust would start an interpolation. Interpolating the constant as an
// expression renders the text verbatim.
//
// The C program includes cosmos.h only. `rigid_body.h` and `cosmos.h` both
// typedef struct Bool, so one translation unit cannot include both: the
// formula-layer budget is a Rust block, and the program reaches the same
// Hohmann departure through the cosmos ABI's own exit.

const MA_BUDGET_RUST: &str = r##"use mps_formula::celestial_data::{AU, CelestialBodyId, MARS_EQ_RADIUS, MARS_GM, SUN_GM};
use mps_formula::ephemeris::solar_system_body;
use mps_formula::spaceflight::hohmann_transfer;

// The mean orbital radii are the JPL Table 1 elements, not the Mars parameter
// row: 1.00000261 AU for Earth and 1.52371034 AU for Mars.
let earth = solar_system_body(CelestialBodyId::Earth).expect("Earth is in the table");
let mars = solar_system_body(CelestialBodyId::Mars).expect("Mars is in the table");
let r1 = earth.semi_major_axis_au * AU;
let r2 = mars.semi_major_axis_au * AU;

// Two tangential impulses on the ellipse whose ends are r1 and r2.
let plan = hohmann_transfer(SUN_GM, r1, r2).expect("both radii are positive");
println!("dv1 {:.2} m/s, dv2 {:.2} m/s, total {:.2} m/s",
         plan.delta_v1, plan.delta_v2, plan.total_delta_v);
println!("a_t {:.6e} m, transfer time {:.2} s = {:.2} d",
         0.5 * (r1 + r2), plan.transfer_time, plan.transfer_time / 86_400.0);

// The Mars row's GM and equatorial radius answer a different question: the
// circular speed just above the surface, not the heliocentric arrival speed.
let v_mars = (MARS_GM / MARS_EQ_RADIUS).sqrt();
println!("Mars surface circular speed {:.2} m/s", v_mars);
"##;

const MA_WINDOW_RUST: &str = r##"use mps_formula::celestial_data::{AU, CelestialBodyId, SUN_GM};
use mps_formula::ephemeris::solar_system_body;
use mps_formula::spaceflight::{hohmann_transfer, rendezvous_phase_angle};

let r1 = solar_system_body(CelestialBodyId::Earth).expect("Earth").semi_major_axis_au * AU;
let r2 = solar_system_body(CelestialBodyId::Mars).expect("Mars").semi_major_axis_au * AU;
let tof = hohmann_transfer(SUN_GM, r1, r2).expect("positive radii").transfer_time;

// Analytic window: Mars must lead Earth by half a turn minus the angle Mars
// sweeps while the spacecraft coasts. The formula layer has no launch-window
// scan, so this derivation is the window.
let n_earth = (SUN_GM / (r1 * r1 * r1)).sqrt();
let n_mars = (SUN_GM / (r2 * r2 * r2)).sqrt();
let departure = std::f64::consts::PI - n_mars * tof; // nonzero: Mars leads
let arrival = std::f64::consts::PI - n_earth * tof;  // negative: Mars trails
let synodic = std::f64::consts::TAU / (n_earth - n_mars);

// The layer's rendezvous exit reproduces the departure angle exactly.
let checked = rendezvous_phase_angle(SUN_GM, r1, r2).expect("positive radii");
assert!((checked - departure).abs() < 1.0e-12);

println!("departure {:.2} deg, arrival {:.2} deg",
         departure.to_degrees(), arrival.to_degrees());
println!("synodic {:.2} s = {:.2} d", synodic, synodic / 86_400.0);
"##;

const MA_TRANSFER_C: &str = r##"// transfer.c -- one translation unit, cosmos.h only. The formula-layer budget
// is the Rust block on this page; rigid_body.h cannot be included here.
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU_SUN  1.3271244004193938e20  // SUN_GM, m^3/s^2
#define AU      1.495978707e11         // exact AU, m
#define A_EARTH 1.00000261             // Earth mean semi-major axis, AU
#define A_MARS  1.52371034             // Mars mean semi-major axis, AU
#define MASS    5000.0                 // kg at departure
#define PI      3.14159265358979323846
#define DT      10.0                   // s, the hard step cap

// Command protocol v3 slot layout: the offsets are the arena header's, not
// this program's choice. Type 4 = ApplyImpulse, arguments in N s at the centre
// of mass; the body index is the arena index, not the packed handle.
static void write_impulse(unsigned char *a, uint32_t body_index,
                          double jx, double jy, double jz) {
    uint64_t ring   = *(uint64_t *)(a + 96);   // cmd_ring_offset
    uint32_t stride = *(uint32_t *)(a + 56);   // cmd_slot_stride
    uint32_t cap    = *(uint32_t *)(a + 28);   // max_commands
    uint32_t n      = *(uint32_t *)(a + 44);   // cmd_write = pending commands
    unsigned char *slot = a + ring + (uint64_t)(n % cap) * stride;
    *(uint32_t *)(slot + 0)  = 4;              // ApplyImpulse
    *(uint32_t *)(slot + 4)  = body_index;
    *(double *)(slot + 8)    = jx;
    *(double *)(slot + 16)   = jy;
    *(double *)(slot + 24)   = jz;
    *(uint32_t *)(a + 44)    = n + 1;          // commit: the next step drains it
}

int main(void) {
    const double r1   = AU * A_EARTH;          // 1.49598261e11 m
    const double r2   = AU * A_MARS;           // 2.27943822e11 m
    const double v_c1 = sqrt(MU_SUN / r1);     // 29 784.65 m/s
    const double v_c2 = sqrt(MU_SUN / r2);     // 24 129.14 m/s
    const double a_t  = 0.5 * (r1 + r2);       // 1.88771042e11 m

    // dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening
    struct CosmosWorld *world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
    if (world == NULL) { printf("world creation failed\n"); return 1; }

    // Heliocentric world: the Sun is the only source. Earth and Mars are not
    // registered, because a celestial source sits at the world origin.
    if (!cosmos_world_set_central_body(world, 0)) return 1;    // the Sun, diagnostics
    if (cosmos_world_add_celestial(world, 0, 0) < 0) return 1; // degree 0 = point mass

    // Earth's mean orbit, circular speed, prograde in the xy plane.
    uint64_t ship = cosmos_world_insert_body(world,
            cosmos_satellite_builder(MASS, r1, 0.0, 0.0, 0.0, v_c1, 0.0, 10.0));
    if (ship == 0) { printf("insert failed\n"); return 1; }

    uint64_t base = 0, size = 0;
    if (cosmos_world_create_shared_arena(world, 4, 64, &base, &size) != 1) return 1;
    unsigned char *a = (unsigned char *)base;

    // Mandatory handshake: flags bits 16..32 must declare command protocol 3.
    uint32_t flags = *(uint32_t *)(a + 12);
    *(uint32_t *)(a + 12) = (flags & 0xFFFFu) | (3u << 16);

    // ---- departure: the library's own Hohmann exit gives the post-burn speed
    struct Vec3 v0 = { 0.0, v_c1, 0.0 }, departure;
    if (cosmos_hohmann_departure_velocity(MU_SUN, r1, r2, v0, &departure) != ERR_OK) return 1;

    double dv1 = departure.y - v0.y;                    // 2 944.80 m/s
    double tof = PI * sqrt(a_t * a_t * a_t / MU_SUN);   // 22 366 452.89 s
    printf("dv1 %.2f m/s, impulse %.0f N s, tof %.2f s (%.2f d)\n",
           dv1, MASS * dv1, tof, tof / 86400.0);

    // The burn is an impulse: the arena consumes N s, not m/s.
    write_impulse(a, 0,
                  MASS * (departure.x - v0.x),
                  MASS * (departure.y - v0.y),
                  MASS * (departure.z - v0.z));
    if (cosmos_world_step(world, DT) < 0) return 1;
    if (cosmos_world_get_shared_arena_rejected_commands(world) != 0) return 1;

    // ---- coast half a transfer ellipse: 2 236 645 steps of 10 s -----------
    uint64_t steps = (uint64_t)(tof / DT + 0.5);
    for (uint64_t i = 0; i < steps; i++) {
        if (cosmos_world_step(world, DT) < 0) {
            printf("step rejected at %llu\n", (unsigned long long)i);
            return 1;
        }
    }

    // ---- read the arrival radius back -------------------------------------
    struct Vec3 p, v;
    if (cosmos_body_translation_out(world, ship, &p) != 1) return 1;
    if (cosmos_body_linvel_out(world, ship, &v) != 1) return 1;

    double r     = sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    double speed = sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    double v_a   = sqrt(MU_SUN * (2.0 / r2 - 1.0 / a_t));
    printf("arrival r %.9e m, r / r2 %.6f\n", r, r / r2);
    printf("arrival speed %.2f m/s, circularisation dv2 %.2f m/s\n",
           speed, v_c2 - v_a);

    cosmos_world_destroy(world);
    return 0;
}
"##;

const MA_TRANSFER_FFM: &str = r##"// MarsFfm.java -- the same transfer with no binding layer. The shared arena is
// the part that changes shape: a JNI host passes an address to the command-ring
// writer, while an FFM host maps the segment itself and writes the same offsets.
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class MarsFfm {
    static final Linker LINKER = Linker.nativeLinker();
    static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);   // struct Bool

    static final double MU_SUN  = 1.3271244004193938e20;  // SUN_GM, m^3/s^2
    static final double AU      = 1.495978707e11;         // exact AU, m
    static final double A_EARTH = 1.00000261;              // Earth mean semi-major axis, AU
    static final double A_MARS  = 1.52371034;              // Mars mean semi-major axis, AU
    static final double MASS    = 5000.0;                  // kg at departure
    static final double PI      = 3.14159265358979323846;
    static final double DT      = 10.0;                    // s, the hard step cap

    // Command protocol v3 slot layout: the offsets are the arena header's, not
    // this program's choice. Type 4 = ApplyImpulse, arguments in N s at the
    // centre of mass; the body index is the arena index, not the packed handle.
    static void writeImpulse(MemorySegment a, int bodyIndex,
                             double jx, double jy, double jz) {
        long ring   = a.get(JAVA_LONG, 96L);   // cmd_ring_offset
        int stride  = a.get(JAVA_INT, 56L);    // cmd_slot_stride
        int cap     = a.get(JAVA_INT, 28L);    // max_commands
        int n       = a.get(JAVA_INT, 44L);    // cmd_write = pending commands
        long slot   = ring + (long) (n % cap) * stride;
        a.set(JAVA_INT, slot, 4);              // ApplyImpulse
        a.set(JAVA_INT, slot + 4, bodyIndex);
        a.set(JAVA_DOUBLE, slot + 8, jx);
        a.set(JAVA_DOUBLE, slot + 16, jy);
        a.set(JAVA_DOUBLE, slot + 24, jz);
        a.set(JAVA_INT, 44L, n + 1);           // commit: the next step drains it
    }

    static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor descriptor) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), descriptor);
    }

    static double at(MemorySegment s, long offset) {
        return s.get(C_DOUBLE, offset);
    }

    static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0L, x);
        v.set(C_DOUBLE, 8L, y);
        v.set(C_DOUBLE, 16L, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        String probeLib = args[0];                  // mps_ffm.dll / libmps_ffm.so
        String worldLib = args[1];                  // the mps-jni cdylib: mps.dll / libmps.so

        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
            SymbolLookup lib   = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

            // Probe first: struct Bool is one byte, so a probe call returns a group
            // layout and the handle takes the arena as its first argument.
            MethodHandle supportsFfm = fn(probe, "abi_supports_ffm",
                    FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0)
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle worldCreate = fn(lib, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE));
            MethodHandle setCentralBody = fn(lib, "cosmos_world_set_central_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle addCelestial = fn(lib, "cosmos_world_add_celestial",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT));
            MethodHandle satelliteBuilder = fn(lib, "cosmos_satellite_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle insertBody = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle createArena = fn(lib, "cosmos_world_create_shared_arena",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT,
                            ADDRESS, ADDRESS));
            MethodHandle hohmann = fn(lib, "cosmos_hohmann_departure_velocity",
                    FunctionDescriptor.of(JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            VEC3, ADDRESS));
            MethodHandle worldStep = fn(lib, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));
            MethodHandle rejected = fn(lib, "cosmos_world_get_shared_arena_rejected_commands",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS));
            MethodHandle translationOut = fn(lib, "cosmos_body_translation_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle linvelOut = fn(lib, "cosmos_body_linvel_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle worldDestroy = fn(lib, "cosmos_world_destroy",
                    FunctionDescriptor.ofVoid(ADDRESS));

            final double r1   = AU * A_EARTH;            // 1.49598261e11 m
            final double r2   = AU * A_MARS;             // 2.27943822e11 m
            final double vC1  = Math.sqrt(MU_SUN / r1);  // 29 784.65 m/s
            final double vC2  = Math.sqrt(MU_SUN / r2);  // 24 129.14 m/s
            final double aT   = 0.5 * (r1 + r2);         // 1.88771042e11 m

            // dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening
            MemorySegment world = (MemorySegment) worldCreate.invokeExact(DT, 8, 0, 2, 1, 0.0);
            if (world.address() == 0L) throw new IllegalStateException("world creation failed");

            // Heliocentric world: the Sun is the only source.
            if ((byte) setCentralBody.invokeExact(world, 0) == 0)
                throw new IllegalStateException("central body");
            if ((int) addCelestial.invokeExact(world, 0, 0) < 0)
                throw new IllegalStateException("celestial");

            // Earth's mean orbit, circular speed, prograde in the xy plane.
            MemorySegment shipBuilder = (MemorySegment) satelliteBuilder.invokeExact(
                    MASS, r1, 0.0, 0.0, 0.0, vC1, 0.0, 10.0);
            long ship = (long) insertBody.invokeExact(world, shipBuilder);
            if (ship == 0L) throw new IllegalStateException("insert failed");

            MemorySegment outAddress = arena.allocate(JAVA_LONG);
            MemorySegment outSize = arena.allocate(JAVA_LONG);
            if ((int) createArena.invokeExact(world, 4, 64, outAddress, outSize) != 1)
                throw new IllegalStateException("shared arena");
            MemorySegment a = MemorySegment.ofAddress(outAddress.get(JAVA_LONG, 0L))
                    .reinterpret(outSize.get(JAVA_LONG, 0L));

            // Mandatory handshake: flags bits 16..32 must declare command protocol 3.
            int flags = a.get(JAVA_INT, 12L);
            a.set(JAVA_INT, 12L, (flags & 0xFFFF) | (3 << 16));

            // ---- departure: the library's own Hohmann exit gives the post-burn speed
            MemorySegment v0 = vec(arena, 0.0, vC1, 0.0);
            MemorySegment departure = arena.allocate(VEC3);
            if ((int) hohmann.invokeExact(MU_SUN, r1, r2, v0, departure) != 0)
                throw new IllegalStateException("hohmann departure");

            double dv1 = at(departure, 8) - at(v0, 8);                    // 2 944.80 m/s
            double tof = PI * Math.sqrt(aT * aT * aT / MU_SUN);           // 22 366 452.89 s
            System.out.printf("dv1 %.2f m/s, impulse %.0f N s, tof %.2f s (%.2f d)%n",
                    dv1, MASS * dv1, tof, tof / 86400.0);

            // The burn is an impulse: the arena consumes N s, not m/s.
            writeImpulse(a, 0,
                    MASS * (at(departure, 0) - at(v0, 0)),
                    MASS * (at(departure, 8) - at(v0, 8)),
                    MASS * (at(departure, 16) - at(v0, 16)));
            if ((int) worldStep.invokeExact(world, DT) < 0)
                throw new IllegalStateException("burn step");
            if ((int) rejected.invokeExact(world) != 0)
                throw new IllegalStateException("command rejected");

            // ---- coast half a transfer ellipse: 2 236 645 steps of 10 s -----------
            long steps = Math.round(tof / DT);
            for (long i = 0; i < steps; i++) {
                if ((int) worldStep.invokeExact(world, DT) < 0)
                    throw new IllegalStateException("step rejected at " + i);
            }

            // ---- read the arrival radius back -------------------------------------
            MemorySegment p = arena.allocate(VEC3);
            MemorySegment v = arena.allocate(VEC3);
            if ((int) translationOut.invokeExact(world, ship, p) != 1)
                throw new IllegalStateException("translation_out");
            if ((int) linvelOut.invokeExact(world, ship, v) != 1)
                throw new IllegalStateException("linvel_out");

            double r = Math.sqrt(at(p, 0) * at(p, 0) + at(p, 8) * at(p, 8)
                    + at(p, 16) * at(p, 16));
            double speed = Math.sqrt(at(v, 0) * at(v, 0) + at(v, 8) * at(v, 8)
                    + at(v, 16) * at(v, 16));
            double vA = Math.sqrt(MU_SUN * (2.0 / r2 - 1.0 / aT));
            System.out.printf("arrival r %.9e m, r / r2 %.6f%n", r, r / r2);
            System.out.printf("arrival speed %.2f m/s, circularisation dv2 %.2f m/s%n",
                    speed, vC2 - vA);

            worldDestroy.invokeExact(world);
        }
    }
}"##;

const MA_TRANSFER_RUST: &str = r##"// transfer.rs -- the same transfer as a Rust host: cosmos.h is the only
// contract, so the opaque handles, the by-value Vec3 and every entry are
// declared here. The shared arena is written through the same byte offsets.
use std::f64::consts::PI;

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[repr(C)]
struct CosmosWorld {
    _private: [u8; 0],
}

#[repr(C)]
struct CosmosRigidBodyBuilder {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn cosmos_world_create(
        dt: f64,
        solver_iterations: u32,
        ccd_substeps: u32,
        orbit_integration: u32,
        verlet_substeps: u32,
        n_body_softening_sq: f64,
    ) -> *mut CosmosWorld;
    fn cosmos_world_set_central_body(world: *mut CosmosWorld, id: i32) -> u8;
    fn cosmos_world_add_celestial(
        world: *mut CosmosWorld,
        celestial_id: i32,
        max_sh_degree: u32,
    ) -> i32;
    fn cosmos_satellite_builder(
        mass: f64,
        px: f64,
        py: f64,
        pz: f64,
        vx: f64,
        vy: f64,
        vz: f64,
        radius: f64,
    ) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_world_insert_body(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
    ) -> u64;
    fn cosmos_world_create_shared_arena(
        world: *mut CosmosWorld,
        max_bodies: u32,
        max_commands: u32,
        out_address: *mut u64,
        out_size: *mut u64,
    ) -> i32;
    fn cosmos_hohmann_departure_velocity(
        mu: f64,
        radius1: f64,
        radius2: f64,
        velocity: Vec3,
        out: *mut Vec3,
    ) -> u32;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_world_get_shared_arena_rejected_commands(world: *const CosmosWorld) -> u32;
    fn cosmos_body_translation_out(
        world: *const CosmosWorld,
        body: u64,
        out: *mut Vec3,
    ) -> i32;
    fn cosmos_body_linvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_world_destroy(world: *mut CosmosWorld);
}

const MU_SUN: f64 = 1.3271244004193938e20; // SUN_GM, m^3/s^2
const AU: f64 = 1.495978707e11; // exact AU, m
const A_EARTH: f64 = 1.00000261; // Earth mean semi-major axis, AU
const A_MARS: f64 = 1.52371034; // Mars mean semi-major axis, AU
const MASS: f64 = 5000.0; // kg at departure
const DT: f64 = 10.0; // s, the hard step cap

// Command protocol v3 slot layout: the offsets are the arena header's, not the
// program's choice. Type 4 = ApplyImpulse, arguments in N s at the centre of
// mass; the body index is the arena index, not the packed handle.
unsafe fn write_impulse(a: *mut u8, body_index: u32, jx: f64, jy: f64, jz: f64) {
    unsafe {
        let ring = a.add(96).cast::<u64>().read_unaligned(); // cmd_ring_offset
        let stride = a.add(56).cast::<u32>().read_unaligned(); // cmd_slot_stride
        let cap = a.add(28).cast::<u32>().read_unaligned(); // max_commands
        let n = a.add(44).cast::<u32>().read_unaligned(); // cmd_write = pending commands
        let slot = a.add(ring as usize + (n % cap) as usize * stride as usize);
        slot.cast::<u32>().write_unaligned(4); // ApplyImpulse
        slot.add(4).cast::<u32>().write_unaligned(body_index);
        slot.add(8).cast::<f64>().write_unaligned(jx);
        slot.add(16).cast::<f64>().write_unaligned(jy);
        slot.add(24).cast::<f64>().write_unaligned(jz);
        a.add(44).cast::<u32>().write_unaligned(n + 1); // commit: the next step drains it
    }
}

fn main() {
    unsafe {
        let r1 = AU * A_EARTH; // 1.49598261e11 m
        let r2 = AU * A_MARS; // 2.27943822e11 m
        let v_c1 = (MU_SUN / r1).sqrt(); // 29 784.65 m/s
        let v_c2 = (MU_SUN / r2).sqrt(); // 24 129.14 m/s
        let a_t = 0.5 * (r1 + r2); // 1.88771042e11 m

        // dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening
        let world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
        assert!(!world.is_null(), "world creation failed");

        // Heliocentric world: the Sun is the only source. Earth and Mars are not
        // registered, because a celestial source sits at the world origin.
        assert_ne!(cosmos_world_set_central_body(world, 0), 0); // the Sun, diagnostics
        assert!(cosmos_world_add_celestial(world, 0, 0) >= 0); // degree 0 = point mass

        // Earth's mean orbit, circular speed, prograde in the xy plane.
        let ship = cosmos_world_insert_body(
            world,
            cosmos_satellite_builder(MASS, r1, 0.0, 0.0, 0.0, v_c1, 0.0, 10.0),
        );
        assert_ne!(ship, 0, "insert failed");

        let mut base = 0u64;
        let mut size = 0u64;
        assert_eq!(
            cosmos_world_create_shared_arena(world, 4, 64, &mut base, &mut size),
            1
        );
        let a = base as *mut u8;

        // Mandatory handshake: flags bits 16..32 must declare command protocol 3.
        let flags = a.add(12).cast::<u32>().read_unaligned();
        a.add(12)
            .cast::<u32>()
            .write_unaligned((flags & 0xFFFF) | (3u32 << 16));

        // ---- departure: the library's own Hohmann exit gives the post-burn speed
        let v0 = Vec3 {
            x: 0.0,
            y: v_c1,
            z: 0.0,
        };
        let mut departure = Vec3::default();
        assert_eq!(
            cosmos_hohmann_departure_velocity(MU_SUN, r1, r2, v0, &mut departure),
            0
        );

        let dv1 = departure.y - v0.y; // 2 944.80 m/s
        let tof = PI * (a_t * a_t * a_t / MU_SUN).sqrt(); // 22 366 452.89 s
        println!(
            "dv1 {dv1:.2} m/s, impulse {:.0} N s, tof {tof:.2} s ({:.2} d)",
            MASS * dv1,
            tof / 86400.0
        );

        // The burn is an impulse: the arena consumes N s, not m/s.
        write_impulse(
            a,
            0,
            MASS * (departure.x - v0.x),
            MASS * (departure.y - v0.y),
            MASS * (departure.z - v0.z),
        );
        assert!(cosmos_world_step(world, DT) >= 0);
        assert_eq!(cosmos_world_get_shared_arena_rejected_commands(world), 0);

        // ---- coast half a transfer ellipse: 2 236 645 steps of 10 s ----------
        let steps = (tof / DT + 0.5) as u64;
        for i in 0..steps {
            assert!(cosmos_world_step(world, DT) >= 0, "step rejected at {i}");
        }

        // ---- read the arrival radius back ------------------------------------
        let mut p = Vec3::default();
        let mut v = Vec3::default();
        assert_eq!(cosmos_body_translation_out(world, ship, &mut p), 1);
        assert_eq!(cosmos_body_linvel_out(world, ship, &mut v), 1);

        let r = (p.x * p.x + p.y * p.y + p.z * p.z).sqrt();
        let speed = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
        let v_a = (MU_SUN * (2.0 / r2 - 1.0 / a_t)).sqrt();
        println!("arrival r {r:.9e} m, r / r2 {:.6}", r / r2);
        println!(
            "arrival speed {speed:.2} m/s, circularisation dv2 {:.2} m/s",
            v_c2 - v_a
        );

        cosmos_world_destroy(world);
    }
}"##;

/// Earth to Mars - a complete Hohmann transfer with the synodic window.
///
/// Prose lives in `i18n/locales/*.ftl` (`ma-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
/// Every C name is the generated `cosmos.h`'s and every constant is
/// `mps-formula`'s own; the Mars numbers are `celestial_data`'s and the two
/// mean orbital radii are the ephemeris table's.
pub fn MarsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-mars", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ma-tag") } }
                h1 { class: "page-title", { t!("ma-title") } }
                p { class: "page-desc", { t!("ma-desc") } }
            }
            div { class: "page-index", "T·34" }
        }

            // ── Page intro ─────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("ma-intro") } }
            }

            // ── 1. The Mars row and the two orbital radii ──────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ma-s1-title") } }
                p { class: "p-lead", { t!("ma-s1-p1") } }
                p { class: "p-muted", { t!("ma-s1-p2") } }

                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("ma-s1-th1") } }
                            th { { t!("ma-s1-th2") } }
                            th { { t!("ma-s1-th3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("ma-s1-r1c1") } }
                                td { { t!("ma-s1-r1c2") } }
                                td { { t!("ma-s1-r1c3") } }
                            }
                            tr {
                                td { { t!("ma-s1-r2c1") } }
                                td { { t!("ma-s1-r2c2") } }
                                td { { t!("ma-s1-r2c3") } }
                            }
                            tr {
                                td { { t!("ma-s1-r3c1") } }
                                td { { t!("ma-s1-r3c2") } }
                                td { { t!("ma-s1-r3c3") } }
                            }
                            tr {
                                td { { t!("ma-s1-r4c1") } }
                                td { { t!("ma-s1-r4c2") } }
                                td { { t!("ma-s1-r4c3") } }
                            }
                            tr {
                                td { { t!("ma-s1-r5c1") } }
                                td { { t!("ma-s1-r5c2") } }
                                td { { t!("ma-s1-r5c3") } }
                            }
                            tr {
                                td { { t!("ma-s1-r6c1") } }
                                td { { t!("ma-s1-r6c2") } }
                                td { { t!("ma-s1-r6c3") } }
                            }
                            tr {
                                td { { t!("ma-s1-r7c1") } }
                                td { { t!("ma-s1-r7c2") } }
                                td { { t!("ma-s1-r7c3") } }
                            }
                            tr {
                                td { { t!("ma-s1-r8c1") } }
                                td { { t!("ma-s1-r8c2") } }
                                td { { t!("ma-s1-r8c3") } }
                            }
                        }
                    }
                }

                p { class: "p-muted", { t!("ma-s1-p3") } }
            }

            // ── 2. The Hohmann budget ──────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ma-s2-title") } }
                p { class: "p-lead", { t!("ma-s2-p1") } }
                div { class: "code-block",
                    pre { code { { MA_BUDGET_RUST } } }
                }
                p { class: "p-muted", { t!("ma-s2-p2") } }
                p { class: "p-muted", { t!("ma-s2-p3") } }
                p { class: "p-muted", { t!("ma-s2-p4") } }
            }

            // ── 3. The synodic window ──────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ma-s3-title") } }
                p { class: "p-lead", { t!("ma-s3-p1") } }
                p { class: "p-muted", { t!("ma-s3-p2") } }
                div { class: "code-block",
                    pre { code { { MA_WINDOW_RUST } } }
                }
                p { class: "p-muted", { t!("ma-s3-p3") } }
                p { class: "p-muted", { t!("ma-s3-p4") } }
                p { class: "p-muted", { t!("ma-s3-p5") } }
            }

            // ── 4. The complete transfer program ───────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ma-s4-title") } }
                p { class: "p-lead", { t!("ma-s4-p1") } }
                p { class: "p-muted", { t!("ma-s4-p2") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { MA_TRANSFER_C } } }
                    // No jni frame: cosmos_hohmann_departure_velocity and cosmos_world_get_shared_arena_rejected_commands have no MPSNative entry.
                    pre { "data-lang": "ffm", code { { MA_TRANSFER_FFM } } }
                    pre { "data-lang": "rust", code { { MA_TRANSFER_RUST } } }
                }
                p { class: "p-muted", { t!("ma-s4-p3") } }
                p { class: "p-muted", { t!("ma-s4-p4") } }
                p { class: "p-muted", { t!("ma-s4-p5") } }
                div { class: "callout-note",
                    p { { t!("ma-s4-note") } }
                }
                p { class: "p-muted", { t!("ma-s4-p6") } }
            }

        }
    }
}
