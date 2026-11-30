// 由 `ephemeris.rs` 通过 `include!` 引入。单独一个文件是为了让「数据」与「公式」
// 在阅读时分得开：改数据不必穿过一堆函数。
//
// 数据来源与精度声明见 `ephemeris.rs` 的模块文档。所有根数取自
// JPL SSD "Approximate Positions of the Planets" Table 1（相对 J2000 平黄道，
// 标称有效 1800–2050 AD）；倾角与自转周期取自 NASA NSSDC Planetary Fact Sheet。
//
// 域 / 星域索引全部是 0：太阳系整体落在域 (0,0,0) 的星域 (0,0,0) 里
// （域边长 2^80 m ≈ 1.28 亿光年，星域边长 2^53 m ≈ 0.95 光年）。

const SUN: SolarSystemBody = SolarSystemBody {
    celestial_id: CelestialBodyId::Sun,
    name: "Sun",
    // 太阳在日心坐标的原点。根数填 0 而不是编一个 a=0 的「轨道」，
    // 因为 `elements_at` 会被 state_at 调；调用方应当跳过太阳本身。
    semi_major_axis_au: 0.0,
    eccentricity: 0.0,
    inclination_deg: 0.0,
    mean_longitude_deg: 0.0,
    longitude_of_perihelion_deg: 0.0,
    longitude_of_ascending_node_deg: 0.0,
    semi_major_axis_rate: 0.0,
    eccentricity_rate: 0.0,
    inclination_rate: 0.0,
    mean_longitude_rate: 0.0,
    longitude_of_perihelion_rate: 0.0,
    longitude_of_ascending_node_rate: 0.0,
    // 太阳自转轴相对黄道约 7.25°。
    obliquity_deg: 7.25,
    // 赤道自转周期 25.38 日（Carrington 会合周期是 27.275 d，别混）。
    sidereal_rotation_period_s: 25.38 * SECONDS_PER_DAY,
    domain_index: (0, 0, 0),
    sector_index: (0, 0, 0),
    domain_edge_exp: 80,
    sector_edge_exp: 53,
};

const MERCURY: SolarSystemBody = SolarSystemBody {
    celestial_id: CelestialBodyId::Mercury,
    name: "Mercury",
    semi_major_axis_au: 0.38709927,
    eccentricity: 0.20563593,
    inclination_deg: 7.00497902,
    mean_longitude_deg: 252.25032350,
    longitude_of_perihelion_deg: 77.45779628,
    longitude_of_ascending_node_deg: 48.33076593,
    semi_major_axis_rate: 0.00000037,
    eccentricity_rate: 0.00001906,
    inclination_rate: -0.00594749,
    mean_longitude_rate: 149472.67411175,
    longitude_of_perihelion_rate: 0.16047689,
    longitude_of_ascending_node_rate: -0.12534081,
   obliquity_deg: 0.034,
    sidereal_rotation_period_s: 1407.6 * 3600.0,
    domain_index: (0, 0, 0),
    sector_index: (0, 0, 0),
    domain_edge_exp: 80,
    sector_edge_exp: 53,
};

const VENUS: SolarSystemBody = SolarSystemBody {
    celestial_id: CelestialBodyId::Venus,
    name: "Venus",
    semi_major_axis_au: 0.72333566,
    eccentricity: 0.00677672,
    inclination_deg: 3.39467605,
    mean_longitude_deg: 181.97909950,
    longitude_of_perihelion_deg: 131.60246718,
    longitude_of_ascending_node_deg: 76.67984255,
    semi_major_axis_rate: 0.00000390,
    eccentricity_rate: -0.00004107,
    inclination_rate: -0.00078890,
    mean_longitude_rate: 58517.81538729,
    longitude_of_perihelion_rate: 0.00268329,
    longitude_of_ascending_node_rate: -0.27769418,
    // 177.4° = 几乎倒立，即**逆向**自转。负周期与它一致（双重表达同一件事，
    // 因为下游有人用倾角、有人用周期符号）。
    obliquity_deg: 177.4,
    sidereal_rotation_period_s: -5832.5 * 3600.0,
    domain_index: (0, 0, 0),
    sector_index: (0, 0, 0),
    domain_edge_exp: 80,
    sector_edge_exp: 53,
};

const EARTH: SolarSystemBody = SolarSystemBody {
    // JPL Table 1 给的是**地月质心**（EM Bary），不是地球本体。两者相差约
    // 4 700 km（地心到地月质心），比这里任何别的误差都小，但要知道。
    celestial_id: CelestialBodyId::Earth,
    name: "Earth",
    semi_major_axis_au: 1.00000261,
    eccentricity: 0.01671123,
    inclination_deg: -0.00001531,
    mean_longitude_deg: 100.46457166,
    longitude_of_perihelion_deg: 102.93768193,
    longitude_of_ascending_node_deg: 0.0,
    semi_major_axis_rate: 0.00000562,
    eccentricity_rate: -0.00004392,
    inclination_rate: -0.01294668,
    mean_longitude_rate: 35999.37244981,
    longitude_of_perihelion_rate: 0.32327364,
    longitude_of_ascending_node_rate: 0.0,
    // 23.44°：黄赤交角，季节的来源。
    obliquity_deg: 23.4,
    sidereal_rotation_period_s: 23.9344696 * 3600.0,
    domain_index: (0, 0, 0),
    sector_index: (0, 0, 0),
    domain_edge_exp: 80,
    sector_edge_exp: 53,
};

const MARS: SolarSystemBody = SolarSystemBody {
    celestial_id: CelestialBodyId::Mars,
    name: "Mars",
    semi_major_axis_au: 1.52371034,
    eccentricity: 0.09339410,
    inclination_deg: 1.84969142,
    mean_longitude_deg: -4.55343205,
    longitude_of_perihelion_deg: -23.94362959,
    longitude_of_ascending_node_deg: 49.55953891,
    semi_major_axis_rate: 0.00001847,
    eccentricity_rate: 0.00007882,
    inclination_rate: -0.00813131,
    mean_longitude_rate: 19140.30268499,
    longitude_of_perihelion_rate: 0.44441088,
    longitude_of_ascending_node_rate: -0.29257343,
    obliquity_deg: 25.2,
    sidereal_rotation_period_s: 24.6229 * 3600.0,
    domain_index: (0, 0, 0),
    sector_index: (0, 0, 0),
    domain_edge_exp: 80,
    sector_edge_exp: 53,
};

const JUPITER: SolarSystemBody = SolarSystemBody {
    celestial_id: CelestialBodyId::Jupiter,
    name: "Jupiter",
    semi_major_axis_au: 5.20288700,
    eccentricity: 0.04838624,
    inclination_deg: 1.30439695,
    mean_longitude_deg: 34.39644051,
    longitude_of_perihelion_deg: 14.72847983,
    longitude_of_ascending_node_deg: 100.47390909,
    semi_major_axis_rate: -0.00011607,
    eccentricity_rate: -0.00013253,
    inclination_rate: -0.00183714,
    mean_longitude_rate: 3034.74612775,
    longitude_of_perihelion_rate: 0.21252668,
    longitude_of_ascending_node_rate: 0.20469106,
    obliquity_deg: 3.1,
    sidereal_rotation_period_s: 9.925 * 3600.0,
    domain_index: (0, 0, 0),
    sector_index: (0, 0, 0),
    domain_edge_exp: 80,
    sector_edge_exp: 53,
};

const SATURN: SolarSystemBody = SolarSystemBody {
    celestial_id: CelestialBodyId::Saturn,
    name: "Saturn",
    semi_major_axis_au: 9.53667594,
    eccentricity: 0.05386179,
    inclination_deg: 2.48599187,
    mean_longitude_deg: 49.95424423,
    longitude_of_perihelion_deg: 92.59887831,
    longitude_of_ascending_node_deg: 113.66242448,
    semi_major_axis_rate: -0.00125060,
    eccentricity_rate: -0.00050991,
    inclination_rate: 0.00193609,
    mean_longitude_rate: 1222.49362201,
    longitude_of_perihelion_rate: -0.41897216,
    longitude_of_ascending_node_rate: -0.28867794,
    // 26.7°：环面与赤道共面，这个值决定环的朝向。
    obliquity_deg: 26.7,
    sidereal_rotation_period_s: 10.656 * 3600.0,
    domain_index: (0, 0, 0),
    sector_index: (0, 0, 0),
    domain_edge_exp: 80,
    sector_edge_exp: 53,
};

const URANUS: SolarSystemBody = SolarSystemBody {
    celestial_id: CelestialBodyId::Uranus,
    name: "Uranus",
    semi_major_axis_au: 19.18916464,
    eccentricity: 0.04725744,
    inclination_deg: 0.77263783,
    mean_longitude_deg: 313.23810451,
    longitude_of_perihelion_deg: 170.95427630,
    longitude_of_ascending_node_deg: 74.01692503,
    semi_major_axis_rate: -0.00196176,
    eccentricity_rate: -0.00004397,
    inclination_rate: -0.00242939,
    mean_longitude_rate: 428.48202785,
    longitude_of_perihelion_rate: 0.40805281,
    longitude_of_ascending_node_rate: 0.04240589,
    // 97.8°：几乎躺在轨道面上转。倾成 0 会让它的 J2 力矩方向完全错。
    obliquity_deg: 97.8,
    sidereal_rotation_period_s: -17.24 * 3600.0,
    domain_index: (0, 0, 0),
    sector_index: (0, 0, 0),
    domain_edge_exp: 80,
    sector_edge_exp: 53,
};

const NEPTUNE: SolarSystemBody = SolarSystemBody {
    celestial_id: CelestialBodyId::Neptune,
    name: "Neptune",
    semi_major_axis_au: 30.06992276,
    eccentricity: 0.00859048,
    inclination_deg: 1.77004347,
    mean_longitude_deg: -55.12002969,
    longitude_of_perihelion_deg: 44.96476227,
    longitude_of_ascending_node_deg: 131.78422574,
    semi_major_axis_rate: 0.00026291,
    eccentricity_rate: 0.00005105,
    inclination_rate: 0.00035372,
    mean_longitude_rate: 218.45945325,
    longitude_of_perihelion_rate: -0.32241464,
    longitude_of_ascending_node_rate: -0.00508664,
    obliquity_deg: 28.3,
    sidereal_rotation_period_s: 16.11 * 3600.0,
    domain_index: (0, 0, 0),
    sector_index: (0, 0, 0),
    domain_edge_exp: 80,
    sector_edge_exp: 53,
};
