use dioxus::prelude::*;
use dioxus_i18n::t;

// The budget is a Rust block against mps-formula; the five C fragments
// concatenate into one program against cosmos.h. The code lives in module
// constants because an rsx! string literal is parsed as a format string, and a
// brace in C or Rust would start an interpolation.

const MO_BUDGET_RS: &str = r##"use mps_formula::astrophysics::hill_sphere_radius;
use mps_formula::celestial_data::{EARTH_GM, G, MOONS};
use mps_formula::spaceflight::{hohmann_transfer, kepler_period};

// ⟦本次转移所依据的三个入口，在所在层中调用。|The three entries this transfer is sized from, called where the layer lives.⟧
let r_leo   = 7.0e6;      // ⟦m，赤道上方 622 km|m, 622 km above the equator⟧
let r_moon  = 3.844e8;    // ⟦m，月球半长轴|m, the Moon's semi-major axis⟧
let aim     = 1.0e7;      // ⟦m，瞄准的距月球中心脱靶距离|m, aimed miss distance from the Moon's centre⟧
let mu_moon = MOONS[0].gm;  // ⟦与刚体插入时使用的 GM 相同|the same GM the body is inserted with⟧

// ⟦hohmann_transfer 填充 delta_v1、delta_v2、total_delta_v、transfer_time。|hohmann_transfer fills delta_v1, delta_v2, total_delta_v, transfer_time.⟧
let budget = hohmann_transfer(EARTH_GM, r_leo, r_moon).expect("valid radii");
let plan   = hohmann_transfer(EARTH_GM, r_leo, r_moon - aim).expect("valid radii");

let v_leo  = (EARTH_GM / r_leo).sqrt();
let v_moon = (EARTH_GM / r_moon).sqrt();
let period = kepler_period(EARTH_GM, r_moon).expect("positive gm and axis");
let phase  = std::f64::consts::PI - std::f64::consts::TAU / period * plan.transfer_time;

// ⟦delta_v2 是“目标半径处的圆轨道速度减去到达速度”，所以|delta_v2 is "circular speed at the target radius minus arrival speed", so the⟧
// ⟦瞄准半径处的到达速度可由它推出，而 v_inf 是与月球自身速度的|arrival speed at the aim radius follows from it, and v_inf is its difference⟧
// ⟦差值。|from the Moon's own speed.⟧
let v_apo = (EARTH_GM / (r_moon - aim)).sqrt() - plan.delta_v2;
let v_inf = v_moon - v_apo;

// ⟦cosmos 入口把中心 GM 除以 G，并从刚体取得卫星质量，|The cosmos entry divides the central GM by G and takes the satellite's mass⟧
// ⟦所以两边都使用这些质量。|from the body, so both sides use these masses.⟧
let hill = hill_sphere_radius(EARTH_GM / G, mu_moon / G, r_moon, 0.0549).expect("valid masses");

println!("v_leo {v_leo:.2}  v_inf {v_inf:.2} m/s");
println!("dv1 budget {:.2}  flown {:.2}  dv2 {:.2}",
         budget.delta_v1, plan.delta_v1, budget.delta_v2);
println!("tof {:.1} s  period {period:.1} s  phase {:.3} deg",
         plan.transfer_time, phase.to_degrees());
println!("hill {hill:.4e} m  mass ratio {:.4}",
         (plan.delta_v1 / (320.0 * 9.80665)).exp());
"##;

const MO_WORLD_C: &str = r##"// ⟦从 622 km 近地轨道到月球的一次探测器转移，分五个阶段。|One probe from a 622 km low Earth orbit to the Moon, in five stages.⟧
// ⟦只包含 cosmos.h；公式层通过其包装函数访问。|Only cosmos.h is included; the formula layer is asked through its wrappers.⟧
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU_EARTH  3.986004415e14   // ⟦m^3/s^2，EARTH_GM|m^3/s^2, EARTH_GM⟧
#define MU_MOON   4.9028e12        // ⟦m^3/s^2，MOONS[0].gm|m^3/s^2, MOONS[0].gm⟧
#define G_SI      6.6743e-11       // ⟦m^3/(kg s^2)|m^3/(kg s^2)⟧
#define R_LEO     7.0e6            // ⟦m，赤道上方 622 km|m, 622 km above the equator⟧
#define R_MOON    3.844e8          // ⟦m，月球半长轴|m, the Moon's semi-major axis⟧
#define E_MOON    0.0549           // ⟦月球轨道的偏心率|eccentricity of the lunar orbit⟧
#define R_SELENE  1.7374e6         // ⟦m，月球平均半径|m, the Moon's mean radius⟧
#define AIM       1.0e7            // ⟦m，瞄准的距月球中心脱靶距离|m, aimed miss distance from the Moon's centre⟧
#define DT        10.0             // ⟦s，一个世界步长（ABI 上限）|s, one world step (the ABI cap)⟧
#define PROBE_KG  1000.0

int main(void) {
    const double PI = 3.141592653589793;

    // ⟦---- 1. 解析预算 -----------------------------------------|---- 1. the analytic budget -----------------------------------------⟧
    // ⟦cosmos_hohmann_departure_velocity 运行 hohmann_transfer，并沿给定速度|cosmos_hohmann_departure_velocity runs hohmann_transfer and applies⟧
    // ⟦施加 delta_v1，因此返回 TLI 向量。|delta_v1 along the velocity it is given, so it returns the TLI vector.⟧
    double v_leo = sqrt(MU_EARTH / R_LEO);
    struct Vec3 v0 = { 0.0, v_leo, 0.0 }, v_tli = { 0.0, 0.0, 0.0 };
    if (cosmos_hohmann_departure_velocity(MU_EARTH, R_LEO, R_MOON - AIM, v0, &v_tli) != 0) return 1;
    double dv1 = sqrt(v_tli.x * v_tli.x + v_tli.y * v_tli.y + v_tli.z * v_tli.z) - v_leo;

    // ⟦平均运动 n = sqrt(gm / a^3) 计算两次：转移的半周期是|Mean motion n = sqrt(gm / a^3) twice: the transfer's half period is⟧
    // ⟦pi / n，月球的 n 给出它在这段时间里走了多远。|pi / n, and the Moon's n says how far it travels in that time.⟧
    double n_tli = 0.0, n_moon = 0.0;
    if (cosmos_mean_motion(MU_EARTH, 0.5 * (R_LEO + R_MOON - AIM), &n_tli) != 0) return 1;
    if (cosmos_mean_motion(MU_EARTH, R_MOON, &n_moon) != 0) return 1;
    double tof   = PI / n_tli;
    double phase = PI - n_moon * tof;
    printf("v_leo %.2f  dv1 %.2f  v_tli %.2f m/s\n", v_leo, dv1, v_tli.y);
    printf("tof %.1f s  phase %.3f deg\n", tof, phase * 180.0 / PI);
"##;

const MO_STAGE_C: &str = r##"    // ⟦---- 2. 世界：地球引力场，月球作为移动源 --------|---- 2. the world: Earth's field, the Moon as a moving source --------⟧
    // ⟦dt 10 s，8 次求解器迭代，无 CCD，2 = Yoshida4，1 个 Verlet 子步，|dt 10 s, 8 solver iterations, no CCD, 2 = Yoshida4, 1 Verlet substep,⟧
    // ⟦无 n-body 软化。|no n-body softening.⟧
    struct CosmosWorld *world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
    if (world == NULL) { printf("world create failed\n"); return 1; }

    if (!cosmos_world_set_central_body(world, 3)) return 1;     // ⟦地球：Hill 半径 + 诊断|Earth: Hill radius + diagnostics⟧
    if (cosmos_world_add_celestial(world, 3, 0) < 0) return 1;  // ⟦地球引力场，无 SH 展开|Earth's field, no SH expansion⟧

    // ⟦探测器先插入：命令环通过 arena 索引定位刚体，|The probe goes in first: the command ring addresses bodies by arena⟧
    // ⟦索引即插入顺序，所以探测器是索引 0。|index, which is insertion order, so the probe is index 0.⟧
    uint64_t probe = cosmos_world_insert_body(world,
            cosmos_satellite_builder(PROBE_KG, R_LEO, 0.0, 0.0, 0.0, v_leo, 0.0, 10.0));
    if (probe == 0) { printf("probe insert failed\n"); return 1; }

    // ⟦月球是一个刚体，不是 add_moon：add_moon 把 MOONS[0] 注册为|The Moon is a body, not add_moon: add_moon registers MOONS[0] as a⟧
    // ⟦锚定在世界原点的天体源，而没有 cosmos 入口会移动|celestial source anchored at the world origin, and no cosmos entry moves⟧
    // ⟦天体源，因此探测器会在地球中心感受到月球的 GM。|a celestial source, so the probe would feel the Moon's GM at the centre⟧
    // ⟦作为引力源插入的刚体才位于月球所在之处。|of the Earth. A body inserted as a gravity source is where the Moon is.⟧
    double v_moon = sqrt(MU_EARTH / R_MOON);
    double m_moon = MU_MOON / G_SI;      // ⟦世界所感受到其 GM 的质量|the mass whose GM the world feels⟧
    uint64_t moon = cosmos_world_insert_body_as_gravity_source(world,
            cosmos_satellite_builder(m_moon, R_MOON * cos(phase), R_MOON * sin(phase), 0.0,
                                     -v_moon * sin(phase), v_moon * cos(phase), 0.0, R_SELENE),
            m_moon);
    if (moon == 0) { printf("moon insert failed\n"); return 1; }

    // ⟦公式层 Hill 半径的 cosmos 包装。|The cosmos wrapper of the formula layer's Hill radius.⟧
    double hill = cosmos_hill_radius_for(world, moon, R_MOON, E_MOON);
    printf("hill %.4e m  v_moon %.2f m/s\n", hill, v_moon);
"##;

const MO_TLI_C: &str = r##"    // ⟦---- 3. 通过命令环的地月转移注入 ---------------|---- 3. trans-lunar injection through the command ring ---------------⟧
    uint64_t base = 0, size = 0;
    if (cosmos_world_create_shared_arena(world, 4, 8, &base, &size) != 1) return 1;
    unsigned char *a = (unsigned char *)base;

    // ⟦强制握手：flags 的第 16..32 位声明命令协议 3，|Mandatory handshake: flags bits 16..32 declare command protocol 3, and⟧
    // ⟦排空会拒绝每一条命令，直到该字被写入。|the drain rejects every command until that word is written.⟧
    uint32_t flags = *(uint32_t *)(a + 12);
    *(uint32_t *)(a + 12) = (flags & 0xFFFFu) | (3u << 16);

    // ⟦CommandType 2 = SetVelocity：a0..a2 是以 m/s 表示的绝对速度。|CommandType 2 = SetVelocity: a0..a2 is the absolute velocity in m/s. The⟧
    // ⟦探测器仍位于 (R_LEO, 0, 0) 且速度为插入速度，所以|probe is still at (R_LEO, 0, 0) with its insertion velocity, so the⟧
    // ⟦公式层返回的向量就是完整的点火。|vector the formula layer returned is the whole burn.⟧
    uint64_t ring   = *(uint64_t *)(a + 96);   // ⟦cmd_ring_offset|cmd_ring_offset⟧
    uint32_t stride = *(uint32_t *)(a + 56);   // ⟦cmd_slot_stride|cmd_slot_stride⟧
    uint32_t cap    = *(uint32_t *)(a + 28);   // ⟦max_commands|max_commands⟧
    uint32_t n      = *(uint32_t *)(a + 44);   // ⟦cmd_write：待处理命令|cmd_write: pending commands⟧
    unsigned char *slot = a + ring + (uint64_t)(n % cap) * stride;
    *(uint32_t *)(slot + 0)  = 2;              // ⟦SetVelocity|SetVelocity⟧
    *(uint32_t *)(slot + 4)  = 0;              // ⟦探测器的 arena 索引|arena index of the probe⟧
    *(double *)(slot + 8)    = v_tli.x;
    *(double *)(slot + 16)   = v_tli.y;
    *(double *)(slot + 24)   = v_tli.z;
    *(uint32_t *)(a + 44)    = n + 1;          // ⟦提交：下一步会排空它|commit: the next step drains it⟧

    if (cosmos_world_step(world, DT) < 0) return 1;
    if (cosmos_world_get_shared_arena_rejected_commands(world) != 0) {
        printf("the injection command was rejected\n");
        return 1;
    }
"##;

const MO_COAST_C: &str = r##"    // ⟦---- 4. 滑行至月球近心点 -----------------------------|---- 4. the coast to the lunar periapsis -----------------------------⟧
    struct Vec3 p, v, mp, mv;
    int inside = 0, reached = 0, steps = 0;
    double prev = 0.0, dist = 0.0, v_rel = 0.0;
    for (; steps < 60000; steps++) {
        if (cosmos_world_step(world, DT) < 0) return 1;
        cosmos_body_translation_out(world, probe, &p);
        cosmos_body_linvel_out(world, probe, &v);
        cosmos_body_translation_out(world, moon, &mp);
        cosmos_body_linvel_out(world, moon, &mv);

        double dx = p.x - mp.x, dy = p.y - mp.y, dz = p.z - mp.z;
        double wx = v.x - mv.x, wy = v.y - mv.y, wz = v.z - mv.z;
        dist  = sqrt(dx * dx + dy * dy + dz * dz);
        v_rel = sqrt(wx * wx + wy * wy + wz * wz);
        double rdot = dx * wx + dy * wy + dz * wz;

        if (!inside) {                              // ⟦等待进入 Hill 球|wait for the Hill sphere⟧
            if (dist < hill) { inside = 1; prev = rdot; }
            continue;
        }
        if (prev <= 0.0 && rdot > 0.0) {             // ⟦距离变化率转向|the range rate turns⟧
            reached = 1;
            break;
        }
        prev = rdot;
    }
    if (!reached) {
        printf("no lunar periapsis in %d steps\n", steps);
        cosmos_world_destroy(world);
        return 1;
    }
    printf("steps %d  r_min %.4e m  v_rel %.2f m/s\n", steps, dist, v_rel);
"##;

const MO_READ_C: &str = r##"    // ⟦---- 5. 读回：状态入口、批量快照、捕获预算 -----|---- 5. read-back: state entries, batch snapshot, capture budget -----⟧
    struct Vec3 pos, vel;
    if (cosmos_body_translation_out(world, probe, &pos) != 1) return 1;
    if (cosmos_body_linvel_out(world, probe, &vel) != 1) return 1;

    // ⟦每个动态刚体 7 个 f64：位置 x y z，然后是四元数 i j k w。|7 f64 per dynamic body: position x y z, then the quaternion i j k w.⟧
    uint64_t handles[4];
    double values[4 * 7];
    uint32_t written = cosmos_world_dynamic_body_snapshot(world, handles, values, 4);
    if (written == 0) return 1;

    uint32_t row = 0;                       // ⟦按句柄匹配，绝不按顺序|match the handle, never the order⟧
    for (uint32_t i = 0; i < written; i++) {
        if (handles[i] == probe) row = i;
    }

    double r_geo = sqrt(pos.x * pos.x + pos.y * pos.y + pos.z * pos.z);
    double speed = sqrt(vel.x * vel.x + vel.y * vel.y + vel.z * vel.z);
    printf("state r %.6e m  speed %.2f m/s\n", r_geo, speed);
    printf("slot %u (%.6e, %.6e, %.6e) m\n", row,
           values[row * 7], values[row * 7 + 1], values[row * 7 + 2]);

    // ⟦在测得的近心点捕获：在探测器所在位置圆化。|Capture at the measured periapsis: circularise where the probe is.⟧
    double v_circ = sqrt(MU_MOON / dist);
    double a_lun  = 1.0 / (2.0 / dist - v_rel * v_rel / MU_MOON);
    printf("lunar alt %.0f km  v_circ %.2f  burn %.2f m/s  a %.4e m %s\n",
           (dist - R_SELENE) / 1e3, v_circ, v_rel - v_circ, a_lun,
           a_lun > 0.0 ? "bound" : "hyperbolic");

    cosmos_world_destroy(world);
    return 0;
}
"##;

const MO_RUN_C: &str = r##"// ⟦完整的地月转移：预算、世界、注入、滑行、读回。|The complete Earth-Moon transfer: budget, world, injection, coast, read-back.⟧
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU_EARTH  3.986004415e14   // ⟦m^3/s^2，EARTH_GM|m^3/s^2, EARTH_GM⟧
#define MU_MOON   4.9028e12        // ⟦m^3/s^2，MOONS[0].gm|m^3/s^2, MOONS[0].gm⟧
#define G_SI      6.6743e-11       // ⟦m^3/(kg s^2)|m^3/(kg s^2)⟧
#define R_LEO     7.0e6            // ⟦m，赤道上方 622 km|m, 622 km above the equator⟧
#define R_MOON    3.844e8          // ⟦m，月球半长轴|m, the Moon's semi-major axis⟧
#define E_MOON    0.0549           // ⟦月球轨道的偏心率|eccentricity of the lunar orbit⟧
#define R_SELENE  1.7374e6         // ⟦m，月球平均半径|m, the Moon's mean radius⟧
#define AIM       1.0e7            // ⟦m，瞄准的距月球中心脱靶距离|m, aimed miss distance from the Moon's centre⟧
#define DT        10.0             // ⟦s，一个世界步长（ABI 上限）|s, one world step (the ABI cap)⟧
#define PROBE_KG  1000.0

int main(void) {
    const double PI = 3.141592653589793;

    double v_leo = sqrt(MU_EARTH / R_LEO);
    struct Vec3 v0 = { 0.0, v_leo, 0.0 }, v_tli = { 0.0, 0.0, 0.0 };
    if (cosmos_hohmann_departure_velocity(MU_EARTH, R_LEO, R_MOON - AIM, v0, &v_tli) != 0) return 1;
    double dv1 = sqrt(v_tli.x * v_tli.x + v_tli.y * v_tli.y + v_tli.z * v_tli.z) - v_leo;

    double n_tli = 0.0, n_moon = 0.0;
    if (cosmos_mean_motion(MU_EARTH, 0.5 * (R_LEO + R_MOON - AIM), &n_tli) != 0) return 1;
    if (cosmos_mean_motion(MU_EARTH, R_MOON, &n_moon) != 0) return 1;
    double tof   = PI / n_tli;
    double phase = PI - n_moon * tof;
    printf("v_leo %.2f  dv1 %.2f  v_tli %.2f m/s\n", v_leo, dv1, v_tli.y);
    printf("tof %.1f s  phase %.3f deg\n", tof, phase * 180.0 / PI);

    struct CosmosWorld *world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
    if (world == NULL) { printf("world create failed\n"); return 1; }
    if (!cosmos_world_set_central_body(world, 3)) return 1;
    if (cosmos_world_add_celestial(world, 3, 0) < 0) return 1;

    uint64_t probe = cosmos_world_insert_body(world,
            cosmos_satellite_builder(PROBE_KG, R_LEO, 0.0, 0.0, 0.0, v_leo, 0.0, 10.0));
    if (probe == 0) { printf("probe insert failed\n"); return 1; }

    double v_moon = sqrt(MU_EARTH / R_MOON);
    double m_moon = MU_MOON / G_SI;
    uint64_t moon = cosmos_world_insert_body_as_gravity_source(world,
            cosmos_satellite_builder(m_moon, R_MOON * cos(phase), R_MOON * sin(phase), 0.0,
                                     -v_moon * sin(phase), v_moon * cos(phase), 0.0, R_SELENE),
            m_moon);
    if (moon == 0) { printf("moon insert failed\n"); return 1; }

    double hill = cosmos_hill_radius_for(world, moon, R_MOON, E_MOON);
    printf("hill %.4e m  v_moon %.2f m/s\n", hill, v_moon);

    uint64_t base = 0, size = 0;
    if (cosmos_world_create_shared_arena(world, 4, 8, &base, &size) != 1) return 1;
    unsigned char *a = (unsigned char *)base;

    uint32_t flags = *(uint32_t *)(a + 12);
    *(uint32_t *)(a + 12) = (flags & 0xFFFFu) | (3u << 16);

    uint64_t ring   = *(uint64_t *)(a + 96);
    uint32_t stride = *(uint32_t *)(a + 56);
    uint32_t cap    = *(uint32_t *)(a + 28);
    uint32_t n      = *(uint32_t *)(a + 44);
    unsigned char *slot = a + ring + (uint64_t)(n % cap) * stride;
    *(uint32_t *)(slot + 0)  = 2;              // ⟦SetVelocity|SetVelocity⟧
    *(uint32_t *)(slot + 4)  = 0;              // ⟦探测器的 arena 索引|arena index of the probe⟧
    *(double *)(slot + 8)    = v_tli.x;
    *(double *)(slot + 16)   = v_tli.y;
    *(double *)(slot + 24)   = v_tli.z;
    *(uint32_t *)(a + 44)    = n + 1;

    if (cosmos_world_step(world, DT) < 0) return 1;
    if (cosmos_world_get_shared_arena_rejected_commands(world) != 0) {
        printf("the injection command was rejected\n");
        return 1;
    }

    struct Vec3 p, v, mp, mv;
    int inside = 0, reached = 0, steps = 0;
    double prev = 0.0, dist = 0.0, v_rel = 0.0;
    for (; steps < 60000; steps++) {
        if (cosmos_world_step(world, DT) < 0) return 1;
        cosmos_body_translation_out(world, probe, &p);
        cosmos_body_linvel_out(world, probe, &v);
        cosmos_body_translation_out(world, moon, &mp);
        cosmos_body_linvel_out(world, moon, &mv);

        double dx = p.x - mp.x, dy = p.y - mp.y, dz = p.z - mp.z;
        double wx = v.x - mv.x, wy = v.y - mv.y, wz = v.z - mv.z;
        dist  = sqrt(dx * dx + dy * dy + dz * dz);
        v_rel = sqrt(wx * wx + wy * wy + wz * wz);
        double rdot = dx * wx + dy * wy + dz * wz;

        if (!inside) {
            if (dist < hill) { inside = 1; prev = rdot; }
            continue;
        }
        if (prev <= 0.0 && rdot > 0.0) {
            reached = 1;
            break;
        }
        prev = rdot;
    }
    if (!reached) {
        printf("no lunar periapsis in %d steps\n", steps);
        cosmos_world_destroy(world);
        return 1;
    }
    printf("steps %d  r_min %.4e m  v_rel %.2f m/s\n", steps, dist, v_rel);

    struct Vec3 pos, vel;
    if (cosmos_body_translation_out(world, probe, &pos) != 1) return 1;
    if (cosmos_body_linvel_out(world, probe, &vel) != 1) return 1;

    uint64_t handles[4];
    double values[4 * 7];
    uint32_t written = cosmos_world_dynamic_body_snapshot(world, handles, values, 4);
    if (written == 0) return 1;

    uint32_t row = 0;
    for (uint32_t i = 0; i < written; i++) {
        if (handles[i] == probe) row = i;
    }

    double r_geo = sqrt(pos.x * pos.x + pos.y * pos.y + pos.z * pos.z);
    double speed = sqrt(vel.x * vel.x + vel.y * vel.y + vel.z * vel.z);
    printf("state r %.6e m  speed %.2f m/s\n", r_geo, speed);
    printf("slot %u (%.6e, %.6e, %.6e) m\n", row,
           values[row * 7], values[row * 7 + 1], values[row * 7 + 2]);

    double v_circ = sqrt(MU_MOON / dist);
    double a_lun  = 1.0 / (2.0 / dist - v_rel * v_rel / MU_MOON);
    printf("lunar alt %.0f km  v_circ %.2f  burn %.2f m/s  a %.4e m %s\n",
           (dist - R_SELENE) / 1e3, v_circ, v_rel - v_circ, a_lun,
           a_lun > 0.0 ? "bound" : "hyperbolic");

    cosmos_world_destroy(world);
    return 0;
}
"##;

const MO_RUN_FFM: &str = r##"// ⟦MoonTransferFfm.java —— 通过 java.lang.foreign 的完整地月转移。|MoonTransferFfm.java -- the complete Earth-Moon transfer through java.lang.foreign.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.*;

public final class MoonTransferFfm {
    private static final double MU_EARTH = 3.986004415e14;   // ⟦m^3/s^2，EARTH_GM|m^3/s^2, EARTH_GM⟧
    private static final double MU_MOON  = 4.9028e12;        // ⟦m^3/s^2，MOONS[0].gm|m^3/s^2, MOONS[0].gm⟧
    private static final double G_SI     = 6.6743e-11;       // ⟦m^3/(kg s^2)|m^3/(kg s^2)⟧
    private static final double R_LEO    = 7.0e6;            // ⟦m，赤道上方 622 km|m, 622 km above the equator⟧
    private static final double R_MOON   = 3.844e8;          // ⟦m，月球半长轴|m, the Moon's semi-major axis⟧
    private static final double E_MOON   = 0.0549;           // ⟦月球轨道的偏心率|eccentricity of the lunar orbit⟧
    private static final double R_SELENE = 1.7374e6;         // ⟦m，月球平均半径|m, the Moon's mean radius⟧
    private static final double AIM      = 1.0e7;            // ⟦m，瞄准的脱靶距离|m, aimed miss distance⟧
    private static final double DT       = 10.0;             // ⟦s，一个世界步长（ABI 上限）|s, one world step (the ABI cap)⟧
    private static final double PROBE_KG = 1000.0;

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    // ⟦struct Bool 是一个字节：Bool 返回值是一个分组布局，所以句柄首先接收|struct Bool is one byte: a Bool return is a group layout, so the handle takes⟧
    // ⟦一个 SegmentAllocator，并交回保存该字节的段。|a SegmentAllocator first and hands back the segment that holds the byte.⟧
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    private static final Linker LINKER = Linker.nativeLinker();

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0L, x);
        v.set(C_DOUBLE, 8L, y);
        v.set(C_DOUBLE, 16L, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        System.load(args[0]);                              // ⟦mps-jni cdylib（libmps）|the mps-jni cdylib (libmps)⟧
        SymbolLookup lib = SymbolLookup.loaderLookup();

        try (Arena arena = Arena.ofConfined()) {
            if (((MemorySegment) fn(lib, "abi_supports_ffm", FunctionDescriptor.of(BOOL))
                    .invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0) {
                throw new IllegalStateException("not an FFM-capable build");
            }

            MethodHandle worldCreate = fn(lib, "cosmos_world_create", FunctionDescriptor.of(
                    ADDRESS, C_DOUBLE, JAVA_INT, JAVA_INT, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle setCentral = fn(lib, "cosmos_world_set_central_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle addCelestial = fn(lib, "cosmos_world_add_celestial",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT));
            MethodHandle satellite = fn(lib, "cosmos_satellite_builder", FunctionDescriptor.of(
                    ADDRESS, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                    C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle insert = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle insertSource = fn(lib, "cosmos_world_insert_body_as_gravity_source",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, C_DOUBLE));
            MethodHandle hill = fn(lib, "cosmos_hill_radius_for",
                    FunctionDescriptor.of(C_DOUBLE, ADDRESS, JAVA_LONG, C_DOUBLE, C_DOUBLE));
            MethodHandle createArena = fn(lib, "cosmos_world_create_shared_arena",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT, ADDRESS, ADDRESS));
            MethodHandle step = fn(lib, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, C_DOUBLE));
            MethodHandle rejected = fn(lib, "cosmos_world_get_shared_arena_rejected_commands",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS));
            MethodHandle translation = fn(lib, "cosmos_body_translation_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle linvel = fn(lib, "cosmos_body_linvel_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle snapshot = fn(lib, "cosmos_world_dynamic_body_snapshot",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, ADDRESS, ADDRESS, JAVA_INT));
            MethodHandle worldDestroy = fn(lib, "cosmos_world_destroy",
                    FunctionDescriptor.ofVoid(ADDRESS));
            MethodHandle departure = fn(lib, "cosmos_hohmann_departure_velocity",
                    FunctionDescriptor.of(JAVA_INT, C_DOUBLE, C_DOUBLE, C_DOUBLE, VEC3, ADDRESS));
            MethodHandle meanMotion = fn(lib, "cosmos_mean_motion",
                    FunctionDescriptor.of(JAVA_INT, C_DOUBLE, C_DOUBLE, ADDRESS));

            // ⟦---- 1. 解析预算 -------------------------------------|---- 1. the analytic budget -------------------------------------⟧
            double vLeo = Math.sqrt(MU_EARTH / R_LEO);
            MemorySegment vTli = arena.allocate(VEC3);
            if ((int) departure.invokeExact(MU_EARTH, R_LEO, R_MOON - AIM,
                    vec(arena, 0.0, vLeo, 0.0), vTli) != 0) {
                throw new IllegalStateException("departure velocity");
            }
            double dv1 = Math.sqrt(vTli.get(C_DOUBLE, 0L) * vTli.get(C_DOUBLE, 0L)
                    + vTli.get(C_DOUBLE, 8L) * vTli.get(C_DOUBLE, 8L)
                    + vTli.get(C_DOUBLE, 16L) * vTli.get(C_DOUBLE, 16L)) - vLeo;

            MemorySegment nTli = arena.allocate(C_DOUBLE), nMoon = arena.allocate(C_DOUBLE);
            // ⟦0 = ERR_OK；非零状态即拒绝。|0 = ERR_OK; a non-zero status is the rejection.⟧
            if ((int) meanMotion.invokeExact(MU_EARTH, 0.5 * (R_LEO + R_MOON - AIM), nTli) != 0
                    || (int) meanMotion.invokeExact(MU_EARTH, R_MOON, nMoon) != 0) {
                throw new IllegalStateException("mean motion");
            }
            double tof = Math.PI / nTli.get(C_DOUBLE, 0L);
            double phase = Math.PI - nMoon.get(C_DOUBLE, 0L) * tof;
            System.out.printf("v_leo %.2f  dv1 %.2f  v_tli %.2f m/s%n",
                    vLeo, dv1, vTli.get(C_DOUBLE, 8L));
            System.out.printf("tof %.1f s  phase %.3f deg%n", tof, Math.toDegrees(phase));

            // ⟦---- 2. 世界：地球引力场，月球作为移动源 ----|---- 2. the world: Earth's field, the Moon as a moving source ----⟧
            MemorySegment world = (MemorySegment) worldCreate.invokeExact(10.0, 8, 0, 2, 1, 0.0);
            if (world.address() == 0L) throw new IllegalStateException("world create failed");
            if ((byte) setCentral.invokeExact(world, 3) == 0) {
                throw new IllegalStateException("central body");
            }
            if ((int) addCelestial.invokeExact(world, 3, 0) < 0) {
                throw new IllegalStateException("celestial");
            }

            long probe = (long) insert.invokeExact(world, (MemorySegment) satellite.invokeExact(
                    PROBE_KG, R_LEO, 0.0, 0.0, 0.0, vLeo, 0.0, 10.0));
            if (probe == 0L) throw new IllegalStateException("probe insert failed");

            double vMoon = Math.sqrt(MU_EARTH / R_MOON);
            double mMoon = MU_MOON / G_SI;      // ⟦世界所感受到其 GM 的质量|the mass whose GM the world feels⟧
            long moon = (long) insertSource.invokeExact(world,
                    (MemorySegment) satellite.invokeExact(mMoon,
                            R_MOON * Math.cos(phase), R_MOON * Math.sin(phase), 0.0,
                            -vMoon * Math.sin(phase), vMoon * Math.cos(phase), 0.0, R_SELENE),
                    mMoon);
            if (moon == 0L) throw new IllegalStateException("moon insert failed");

            double hillRadius = (double) hill.invokeExact(world, moon, R_MOON, E_MOON);
            System.out.printf("hill %.4e m  v_moon %.2f m/s%n", hillRadius, vMoon);

            // ⟦---- 3. 通过命令环的地月转移注入 -----------|---- 3. trans-lunar injection through the command ring -----------⟧
            MemorySegment base = arena.allocate(JAVA_LONG), bytes = arena.allocate(JAVA_LONG);
            if ((int) createArena.invokeExact(world, 4, 8, base, bytes) != 1) {
                throw new IllegalStateException("arena create failed");
            }
            MemorySegment a = MemorySegment.ofAddress(base.get(JAVA_LONG, 0L))
                    .reinterpret(bytes.get(JAVA_LONG, 0L));
            // ⟦强制握手：flags 的第 16..32 位声明命令协议 3。|Mandatory handshake: flags bits 16..32 declare command protocol 3.⟧
            a.set(JAVA_INT, 12L, (a.get(JAVA_INT, 12L) & 0xFFFF) | (3 << 16));

            long ring = a.get(JAVA_LONG, 96L);          // ⟦cmd_ring_offset|cmd_ring_offset⟧
            int stride = a.get(JAVA_INT, 56L);          // ⟦cmd_slot_stride|cmd_slot_stride⟧
            int cap = a.get(JAVA_INT, 28L);             // ⟦max_commands|max_commands⟧
            int n = a.get(JAVA_INT, 44L);               // ⟦cmd_write|cmd_write⟧
            long slot = ring + (long) (n % cap) * stride;
            a.set(JAVA_INT, slot, 2);                   // ⟦SetVelocity|SetVelocity⟧
            a.set(JAVA_INT, slot + 4L, 0);              // ⟦探测器的 arena 索引|arena index of the probe⟧
            a.set(C_DOUBLE, slot + 8L, vTli.get(C_DOUBLE, 0L));
            a.set(C_DOUBLE, slot + 16L, vTli.get(C_DOUBLE, 8L));
            a.set(C_DOUBLE, slot + 24L, vTli.get(C_DOUBLE, 16L));
            a.set(JAVA_INT, 44L, n + 1);                // ⟦提交|commit⟧

            if ((int) step.invokeExact(world, DT) < 0) throw new IllegalStateException("step");
            if ((int) rejected.invokeExact(world) != 0) {
                throw new IllegalStateException("the injection command was rejected");
            }

            // ⟦---- 4. 滑行至月球近心点 --------------------------|---- 4. the coast to the lunar periapsis --------------------------⟧
            MemorySegment p = arena.allocate(VEC3), v = arena.allocate(VEC3);
            MemorySegment mp = arena.allocate(VEC3), mv = arena.allocate(VEC3);
            boolean inside = false, reached = false;
            double prev = 0.0, dist = 0.0, vRel = 0.0;
            int steps = 0;
            for (; steps < 60_000; steps++) {
                if ((int) step.invokeExact(world, DT) < 0) throw new IllegalStateException("step");
                if ((int) translation.invokeExact(world, probe, p) != 1) throw new IllegalStateException("probe position");
                if ((int) linvel.invokeExact(world, probe, v) != 1) throw new IllegalStateException("probe velocity");
                if ((int) translation.invokeExact(world, moon, mp) != 1) throw new IllegalStateException("moon position");
                if ((int) linvel.invokeExact(world, moon, mv) != 1) throw new IllegalStateException("moon velocity");

                double dx = p.get(C_DOUBLE, 0L) - mp.get(C_DOUBLE, 0L);
                double dy = p.get(C_DOUBLE, 8L) - mp.get(C_DOUBLE, 8L);
                double dz = p.get(C_DOUBLE, 16L) - mp.get(C_DOUBLE, 16L);
                double wx = v.get(C_DOUBLE, 0L) - mv.get(C_DOUBLE, 0L);
                double wy = v.get(C_DOUBLE, 8L) - mv.get(C_DOUBLE, 8L);
                double wz = v.get(C_DOUBLE, 16L) - mv.get(C_DOUBLE, 16L);
                dist = Math.sqrt(dx * dx + dy * dy + dz * dz);
                vRel = Math.sqrt(wx * wx + wy * wy + wz * wz);
                double rdot = dx * wx + dy * wy + dz * wz;

                if (!inside) {                          // ⟦等待进入 Hill 球|wait for the Hill sphere⟧
                    if (dist < hillRadius) { inside = true; prev = rdot; }
                    continue;
                }
                if (prev <= 0.0 && rdot > 0.0) {         // ⟦距离变化率转向|the range rate turns⟧
                    reached = true;
                    break;
                }
                prev = rdot;
            }
            if (!reached) {
                throw new IllegalStateException("no lunar periapsis in " + steps + " steps");
            }
            System.out.printf("steps %d  r_min %.4e m  v_rel %.2f m/s%n", steps, dist, vRel);

            // ⟦---- 5. 读回：状态入口、批量快照、捕获预算 --|---- 5. read-back: state entries, batch snapshot, capture budget --⟧
            if ((int) translation.invokeExact(world, probe, p) != 1) throw new IllegalStateException("state position");
            if ((int) linvel.invokeExact(world, probe, v) != 1) throw new IllegalStateException("state velocity");

            MemorySegment handles = arena.allocate(4 * 8L);
            MemorySegment values = arena.allocate(4 * 7 * 8L);
            int written = (int) snapshot.invokeExact(world, handles, values, 4);
            if (written == 0) throw new IllegalStateException("snapshot");

            int row = 0;                                // ⟦按句柄匹配，绝不按顺序|match the handle, never the order⟧
            for (int i = 0; i < written; i++) {
                if (handles.get(JAVA_LONG, i * 8L) == probe) row = i;
            }

            double rGeo = Math.sqrt(p.get(C_DOUBLE, 0L) * p.get(C_DOUBLE, 0L)
                    + p.get(C_DOUBLE, 8L) * p.get(C_DOUBLE, 8L)
                    + p.get(C_DOUBLE, 16L) * p.get(C_DOUBLE, 16L));
            double speed = Math.sqrt(v.get(C_DOUBLE, 0L) * v.get(C_DOUBLE, 0L)
                    + v.get(C_DOUBLE, 8L) * v.get(C_DOUBLE, 8L)
                    + v.get(C_DOUBLE, 16L) * v.get(C_DOUBLE, 16L));
            System.out.printf("state r %.6e m  speed %.2f m/s%n", rGeo, speed);
            System.out.printf("slot %d (%.6e, %.6e, %.6e) m%n", row,
                    values.get(C_DOUBLE, row * 56L),
                    values.get(C_DOUBLE, row * 56L + 8L),
                    values.get(C_DOUBLE, row * 56L + 16L));

            // ⟦在测得的近心点捕获：在探测器所在位置圆化。|Capture at the measured periapsis: circularise where the probe is.⟧
            double vCirc = Math.sqrt(MU_MOON / dist);
            double aLun = 1.0 / (2.0 / dist - vRel * vRel / MU_MOON);
            System.out.printf("lunar alt %.0f km  v_circ %.2f  burn %.2f m/s  a %.4e m %s%n",
                    (dist - R_SELENE) / 1e3, vCirc, vRel - vCirc, aLun,
                    aLun > 0.0 ? "bound" : "hyperbolic");

            worldDestroy.invokeExact(world);
        }
    }
}"##;

// The complete transfer from a Rust host: cosmos.h is the only contract, so the
// opaque handles, the by-value Vec3 and every entry are declared here.
const MO_RUN_RUST: &str = r##"// ⟦moon_transfer.rs —— 通过 C ABI 的完整地月转移。|moon_transfer.rs -- the complete Earth-Moon transfer through the C ABI.⟧

use std::f64::consts::PI;

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

// ⟦struct Bool 在头文件中是一个字节；本程序不传入任何 Bool，但|struct Bool is one byte in the header; this program passes none, but the⟧
// ⟦仍声明该布局以保持镜像完整。|layout is declared so the mirror stays complete.⟧
#[repr(C)]
struct Bool {
    _0: u8,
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
    fn cosmos_hohmann_departure_velocity(
        mu: f64,
        radius1: f64,
        radius2: f64,
        velocity: Vec3,
        out: *mut Vec3,
    ) -> u32;
    fn cosmos_mean_motion(gm: f64, semi_major_axis: f64, out: *mut f64) -> u32;
    fn cosmos_world_create(
        dt: f64,
        solver_iterations: u32,
        ccd_substeps: u32,
        orbit_integration: u32,
        verlet_substeps: u32,
        n_body_softening_sq: f64,
    ) -> *mut CosmosWorld;
    fn cosmos_world_destroy(world: *mut CosmosWorld);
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
    fn cosmos_world_insert_body_as_gravity_source(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
        mass: f64,
    ) -> u64;
    fn cosmos_hill_radius_for(
        world: *const CosmosWorld,
        body: u64,
        semi_major_axis: f64,
        eccentricity: f64,
    ) -> f64;
    fn cosmos_world_create_shared_arena(
        world: *mut CosmosWorld,
        max_bodies: u32,
        max_commands: u32,
        out_address: *mut u64,
        out_size: *mut u64,
    ) -> i32;
    fn cosmos_world_get_shared_arena_rejected_commands(world: *const CosmosWorld) -> u32;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_body_translation_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_body_linvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_world_dynamic_body_snapshot(
        world: *const CosmosWorld,
        out_handles: *mut u64,
        out_values: *mut f64,
        capacity: u32,
    ) -> u32;
}

const MU_EARTH: f64 = 3.986004415e14; // ⟦m^3/s^2，EARTH_GM|m^3/s^2, EARTH_GM⟧
const MU_MOON: f64 = 4.9028e12; // ⟦m^3/s^2，MOONS[0].gm|m^3/s^2, MOONS[0].gm⟧
const G_SI: f64 = 6.6743e-11; // ⟦m^3/(kg s^2)|m^3/(kg s^2)⟧
const R_LEO: f64 = 7.0e6; // ⟦m，赤道上方 622 km|m, 622 km above the equator⟧
const R_MOON: f64 = 3.844e8; // ⟦m，月球半长轴|m, the Moon's semi-major axis⟧
const E_MOON: f64 = 0.0549; // ⟦月球轨道的偏心率|eccentricity of the lunar orbit⟧
const R_SELENE: f64 = 1.7374e6; // ⟦m，月球平均半径|m, the Moon's mean radius⟧
const AIM: f64 = 1.0e7; // ⟦m，瞄准的距月球中心脱靶距离|m, aimed miss distance from the Moon's centre⟧
const DT: f64 = 10.0; // ⟦s，一个世界步长（ABI 上限）|s, one world step (the ABI cap)⟧
const PROBE_KG: f64 = 1000.0;

fn main() {
    unsafe {
        // ⟦---- 1. 解析预算 ----------------------------------------|---- 1. the analytic budget ----------------------------------------⟧
        // ⟦cosmos_hohmann_departure_velocity 运行 hohmann_transfer，并沿给定速度|cosmos_hohmann_departure_velocity runs hohmann_transfer and applies⟧
        // ⟦施加 delta_v1，因此返回 TLI 向量。|delta_v1 along the velocity it is given, so it returns the TLI vector.⟧
        let v_leo = (MU_EARTH / R_LEO).sqrt();
        let mut v_tli = Vec3::default();
        assert_eq!(
            cosmos_hohmann_departure_velocity(
                MU_EARTH,
                R_LEO,
                R_MOON - AIM,
                Vec3 {
                    x: 0.0,
                    y: v_leo,
                    z: 0.0,
                },
                &mut v_tli,
            ),
            0,
            "departure velocity"
        );
        let dv1 = (v_tli.x * v_tli.x + v_tli.y * v_tli.y + v_tli.z * v_tli.z).sqrt() - v_leo;

        // ⟦平均运动计算两次：转移的半周期是 pi / n，而|Mean motion twice: the transfer's half period is pi / n, and the⟧
        // ⟦月球的 n 给出它在这段时间里走了多远。|Moon's n says how far it travels in that time.⟧
        let mut n_tli = 0.0;
        let mut n_moon = 0.0;
        assert_eq!(
            cosmos_mean_motion(MU_EARTH, 0.5 * (R_LEO + R_MOON - AIM), &mut n_tli),
            0,
            "mean motion"
        );
        assert_eq!(cosmos_mean_motion(MU_EARTH, R_MOON, &mut n_moon), 0);
        let tof = PI / n_tli;
        let phase = PI - n_moon * tof;
        println!(
            "v_leo {:.2}  dv1 {:.2}  v_tli {:.2} m/s",
            v_leo, dv1, v_tli.y
        );
        println!("tof {:.1} s  phase {:.3} deg", tof, phase * 180.0 / PI);

        // ⟦---- 2. 世界：地球引力场，月球作为移动源 -------|---- 2. the world: Earth's field, the Moon as a moving source -------⟧
        // ⟦dt 10 s，8 次求解器迭代，无 CCD，2 = Yoshida4，1 个 Verlet 子步，|dt 10 s, 8 solver iterations, no CCD, 2 = Yoshida4, 1 Verlet substep,⟧
        // ⟦无 n-body 软化。|no n-body softening.⟧
        let world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
        assert!(!world.is_null(), "world create failed");
        assert_ne!(cosmos_world_set_central_body(world, 3), 0, "central body");
        assert!(cosmos_world_add_celestial(world, 3, 0) >= 0, "celestial");

        // ⟦探测器先插入：命令环通过 arena 索引定位刚体，|The probe goes in first: the command ring addresses bodies by arena⟧
        // ⟦索引即插入顺序，所以探测器是索引 0。|index, which is insertion order, so the probe is index 0.⟧
        let probe = cosmos_world_insert_body(
            world,
            cosmos_satellite_builder(PROBE_KG, R_LEO, 0.0, 0.0, 0.0, v_leo, 0.0, 10.0),
        );
        assert_ne!(probe, 0, "probe insert failed");

        // ⟦作为引力源插入的刚体才位于月球所在之处；add_moon|A body inserted as a gravity source is where the Moon is; add_moon⟧
        // ⟦反而会把 MOONS[0] 锚定在世界原点。|would anchor MOONS[0] at the world origin instead.⟧
        let v_moon = (MU_EARTH / R_MOON).sqrt();
        let m_moon = MU_MOON / G_SI; // ⟦世界所感受到其 GM 的质量|the mass whose GM the world feels⟧
        let moon = cosmos_world_insert_body_as_gravity_source(
            world,
            cosmos_satellite_builder(
                m_moon,
                R_MOON * phase.cos(),
                R_MOON * phase.sin(),
                0.0,
                -v_moon * phase.sin(),
                v_moon * phase.cos(),
                0.0,
                R_SELENE,
            ),
            m_moon,
        );
        assert_ne!(moon, 0, "moon insert failed");

        let hill = cosmos_hill_radius_for(world, moon, R_MOON, E_MOON);
        println!("hill {:.4e} m  v_moon {:.2} m/s", hill, v_moon);

        // ⟦---- 3. 通过命令环的地月转移注入 --------------|---- 3. trans-lunar injection through the command ring --------------⟧
        let mut base: u64 = 0;
        let mut size: u64 = 0;
        assert_eq!(
            cosmos_world_create_shared_arena(world, 4, 8, &mut base, &mut size),
            1,
            "arena create failed"
        );
        let a = base as *mut u8;

        // ⟦强制握手：flags 的第 16..32 位声明命令协议 3，|Mandatory handshake: flags bits 16..32 declare command protocol 3, and⟧
        // ⟦排空会拒绝每一条命令，直到该字被写入。|the drain rejects every command until that word is written.⟧
        let flags = (a.add(12) as *const u32).read_unaligned();
        (a.add(12) as *mut u32).write_unaligned((flags & 0xFFFF) | (3 << 16));

        // ⟦CommandType 2 = SetVelocity：a0..a2 是以 m/s 表示的绝对速度。|CommandType 2 = SetVelocity: a0..a2 is the absolute velocity in m/s.⟧
        let ring = (a.add(96) as *const u64).read_unaligned(); // ⟦cmd_ring_offset|cmd_ring_offset⟧
        let stride = (a.add(56) as *const u32).read_unaligned(); // ⟦cmd_slot_stride|cmd_slot_stride⟧
        let cap = (a.add(28) as *const u32).read_unaligned(); // ⟦max_commands|max_commands⟧
        let n = (a.add(44) as *const u32).read_unaligned(); // ⟦cmd_write|cmd_write⟧
        let slot = a.add(ring as usize + (n % cap) as usize * stride as usize);
        (slot as *mut u32).write_unaligned(2); // ⟦SetVelocity|SetVelocity⟧
        (slot.add(4) as *mut u32).write_unaligned(0); // ⟦探测器的 arena 索引|arena index of the probe⟧
        (slot.add(8) as *mut f64).write_unaligned(v_tli.x);
        (slot.add(16) as *mut f64).write_unaligned(v_tli.y);
        (slot.add(24) as *mut f64).write_unaligned(v_tli.z);
        (a.add(44) as *mut u32).write_unaligned(n + 1); // ⟦提交|commit⟧

        assert!(cosmos_world_step(world, DT) >= 0, "step");
        assert_eq!(
            cosmos_world_get_shared_arena_rejected_commands(world),
            0,
            "the injection command was rejected"
        );

        // ⟦---- 4. 滑行至月球近心点 ----------------------------|---- 4. the coast to the lunar periapsis ----------------------------⟧
        let mut p = Vec3::default();
        let mut v = Vec3::default();
        let mut mp = Vec3::default();
        let mut mv = Vec3::default();
        let mut inside = false;
        let mut reached = false;
        let mut prev = 0.0;
        let mut dist = 0.0;
        let mut v_rel = 0.0;
        let mut steps = 0usize;
        loop {
            if steps >= 60_000 {
                break;
            }
            assert!(cosmos_world_step(world, DT) >= 0, "step");
            assert_eq!(
                cosmos_body_translation_out(world, probe, &mut p),
                1,
                "probe position"
            );
            assert_eq!(
                cosmos_body_linvel_out(world, probe, &mut v),
                1,
                "probe velocity"
            );
            assert_eq!(
                cosmos_body_translation_out(world, moon, &mut mp),
                1,
                "moon position"
            );
            assert_eq!(
                cosmos_body_linvel_out(world, moon, &mut mv),
                1,
                "moon velocity"
            );

            let (dx, dy, dz) = (p.x - mp.x, p.y - mp.y, p.z - mp.z);
            let (wx, wy, wz) = (v.x - mv.x, v.y - mv.y, v.z - mv.z);
            dist = (dx * dx + dy * dy + dz * dz).sqrt();
            v_rel = (wx * wx + wy * wy + wz * wz).sqrt();
            let rdot = dx * wx + dy * wy + dz * wz;

            if !inside {
                // ⟦等待进入 Hill 球。|Wait for the Hill sphere.⟧
                if dist < hill {
                    inside = true;
                    prev = rdot;
                }
                steps += 1;
                continue;
            }
            if prev <= 0.0 && rdot > 0.0 {
                // ⟦距离变化率转向：近心点。|The range rate turns: the periapsis.⟧
                reached = true;
                break;
            }
            prev = rdot;
            steps += 1;
        }
        assert!(reached, "no lunar periapsis in {steps} steps");
        println!("steps {steps}  r_min {dist:.4e} m  v_rel {v_rel:.2} m/s");

        // ⟦---- 5. 读回：状态入口、批量快照、捕获预算 ----|---- 5. read-back: state entries, batch snapshot, capture budget ----⟧
        assert_eq!(
            cosmos_body_translation_out(world, probe, &mut p),
            1,
            "state position"
        );
        assert_eq!(
            cosmos_body_linvel_out(world, probe, &mut v),
            1,
            "state velocity"
        );

        // ⟦每个动态刚体 7 个 f64：位置 x y z，然后是四元数 i j k w。|7 f64 per dynamic body: position x y z, then the quaternion i j k w.⟧
        let mut handles = [0u64; 4];
        let mut values = [0.0f64; 4 * 7];
        let written =
            cosmos_world_dynamic_body_snapshot(world, handles.as_mut_ptr(), values.as_mut_ptr(), 4);
        assert_ne!(written, 0, "snapshot");

        // ⟦按句柄匹配，绝不按顺序。|Match the handle, never the order.⟧
        let mut row = 0usize;
        for i in 0..written as usize {
            if handles[i] == probe {
                row = i;
            }
        }

        let r_geo = (p.x * p.x + p.y * p.y + p.z * p.z).sqrt();
        let speed = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
        println!("state r {:.6e} m  speed {:.2} m/s", r_geo, speed);
        println!(
            "slot {row} ({:.6e}, {:.6e}, {:.6e}) m",
            values[row * 7],
            values[row * 7 + 1],
            values[row * 7 + 2]
        );

        // ⟦在测得的近心点捕获：在探测器所在位置圆化。|Capture at the measured periapsis: circularise where the probe is.⟧
        let v_circ = (MU_MOON / dist).sqrt();
        let a_lun = 1.0 / (2.0 / dist - v_rel * v_rel / MU_MOON);
        println!(
            "lunar alt {:.0} km  v_circ {:.2}  burn {:.2} m/s  a {:.4e} m {}",
            (dist - R_SELENE) / 1e3,
            v_circ,
            v_rel - v_circ,
            a_lun,
            if a_lun > 0.0 { "bound" } else { "hyperbolic" }
        );

        cosmos_world_destroy(world);
    }
}"##;

/// Earth-Moon transfer — a patched-conic walkthrough on `mps-cosmos`.
///
/// Prose lives in `i18n/locales/*.ftl`; the code lives in the constants above so
/// a snippet can never be mangled by the i18n pipeline.
pub fn MoonTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-moon", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("mo-tag") } }
                h1 { class: "page-title", { t!("mo-title") } }
                p { class: "page-desc", { t!("mo-desc") } }
            }
            div { class: "page-index", "T·29" }
        }

            // ── Page intro ─────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("mo-intro") } }
            }

            // ── 1. Budget ──────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s1-title") } }
                p { class: "p-lead", { t!("mo-s1-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MO_BUDGET_RS) } } }
                }
                p { class: "p-muted", { t!("mo-s1-p2") } }
                p { class: "p-muted", { t!("mo-s1-p3") } }
                p { class: "p-muted", { t!("mo-s1-p4") } }
            }

            // ── 2. World ───────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s2-title") } }
                p { class: "p-lead", { t!("mo-s2-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MO_WORLD_C) } } }
                }
                p { class: "p-muted", { t!("mo-s2-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MO_STAGE_C) } } }
                }
                p { class: "p-muted", { t!("mo-s2-p3") } }
                p { class: "p-muted", { t!("mo-s2-p4") } }
                div { class: "callout-note",
                    p { { t!("mo-s2-note") } }
                }
            }

            // ── 3. Injection ───────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s3-title") } }
                p { class: "p-lead", { t!("mo-s3-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MO_TLI_C) } } }
                }
                p { class: "p-muted", { t!("mo-s3-p2") } }
                p { class: "p-muted", { t!("mo-s3-p3") } }
            }

            // ── 4. Coast ───────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s4-title") } }
                p { class: "p-lead", { t!("mo-s4-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MO_COAST_C) } } }
                }
                p { class: "p-muted", { t!("mo-s4-p2") } }
                p { class: "p-muted", { t!("mo-s4-p3") } }
            }

            // ── 5. Read-back ───────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s5-title") } }
                p { class: "p-lead", { t!("mo-s5-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(MO_READ_C) } } }
                }
                p { class: "p-muted", { t!("mo-s5-p2") } }
                p { class: "p-muted", { t!("mo-s5-p3") } }
                p { class: "p-muted", { t!("mo-s5-p4") } }
            }

            // ── 6. The complete run ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s6-title") } }
                p { class: "p-lead", { t!("mo-s6-p1") } }
                // No Java JNI frame: cosmos_hohmann_departure_velocity and
                // cosmos_world_get_shared_arena_rejected_commands export no Java_* entry.
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(MO_RUN_C) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(MO_RUN_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(MO_RUN_RUST) } } }
                }
                p { class: "p-muted", { t!("mo-s6-p2") } }
            }

        }
    }
}
