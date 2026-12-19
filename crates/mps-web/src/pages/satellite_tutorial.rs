use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S3_C1: &str = r##"public static native long cosmosWorldCreate(double dt, int solverIterations, int ccdSubsteps,
        int orbitIntegration, int verletSubsteps, double nBodySofteningSq);
public static native boolean cosmosWorldSetCentralBody(long world, int celestialId);
public static native int cosmosWorldAddCelestial(long world, int celestialId, int maxShDegree);
public static native long cosmosSatelliteBuilder(double mass, double px, double py, double pz,
        double vx, double vy, double vz, double radius);
public static native long cosmosWorldInsertBody(long world, long builder);
public static native int cosmosWorldStep(long world, double dt);
public static native int cosmosBodyTranslationOut(long world, long body, long outTranslation);
public static native int cosmosWorldSave(long world, byte[] path);
public static native void cosmosWorldDestroy(long world);

// dt = 1 s, 8 solver iterations, 1 CCD substep, 2 = Yoshida4, 1 Verlet substep, no n-body softening
long world = cosmosWorldCreate(1.0, 8, 1, 2, 1, 0.0);
if (world == 0) throw new IllegalStateException("cosmos world: " + abiLastErrorCode());

cosmosWorldSetCentralBody(world, 3);       // 0 = Sun ... 3 = Earth ... 9 = Neptune; the central body sits at the origin
cosmosWorldAddCelestial(world, 3, 4);      // Earth gravity field, spherical harmonics to degree 4

// 1 t in a 7,000 km circular orbit (~7.546 km/s), radius 1 m
long satellite = cosmosWorldInsertBody(world,
        cosmosSatelliteBuilder(1000.0, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, 1.0));
if (satellite < 0) throw new IllegalStateException("insert: " + abiLastErrorCode());

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24);
    for (int i = 0; i < 5827; i++) {                  // about one orbit (T ~ 5827 s)
        int r = cosmosWorldStep(world, 1.0);           // >0 = advanced milliseconds (1 s -> 1000); <0 = skipped
        if (r < 0) { System.out.println("step " + i + " skipped (" + r + ")"); break; }
    }
    cosmosBodyTranslationOut(world, satellite, p.address());
    System.out.printf("satellite %.1f %.1f %.1f m%n",
            p.get(ValueLayout.JAVA_DOUBLE, 0),
            p.get(ValueLayout.JAVA_DOUBLE, 8),
            p.get(ValueLayout.JAVA_DOUBLE, 16));
}

byte[] path = "/var/tmp/mission.mps".getBytes(java.nio.charset.StandardCharsets.UTF_8);  // must be absolute
int rc = cosmosWorldSave(world, path);              // 1013 not absolute / 1015 not representable
if (rc != 0) System.out.println("save refused: " + rc);

cosmosWorldDestroy(world);"##;

/// Satellite orbit — a focused tutorial split out of the old examples chapter.
pub fn SatelliteTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-satellite", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-sat-tag") } }
                h1 { class: "page-title", { t!("tut-sat-title") } }
                p { class: "page-desc", { t!("tut-sat-desc") } }
            }
            div { class: "page-index", "T·24" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s3-title") } }
                div { class: "code-block",
                    pre { code { { EX_S3_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s3-p2") } }
            }

        }
    }
}
