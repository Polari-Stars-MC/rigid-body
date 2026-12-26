//! Curated common chemical reactions with balanced coefficients and conditions.
//!
//! Each entry carries the balanced stoichiometric terms, phases, a representative
//! temperature/pressure range, catalyst and method. Conditions are textbook or
//! industrial reference ranges, not a safety instruction; strong oxidizers,
//! alkali metals and thermite reactions are hazardous.
//!
//! References:
//! - OpenStax, Chemistry 2e (2019), chapters on stoichiometry, thermochemistry,
//!   aqueous reactions, electrochemistry and kinetics.
//! - P. W. Atkins and J. de Paula, Atkins' Physical Chemistry, 11th ed. (2018).
//! - Representative industrial conditions: Haber-Bosch, contact process,
//!   Ostwald process, steam reforming, water-gas shift and Downs cell.

/// The phase written in an equation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Solid,
    Liquid,
    Gas,
    Aqueous,
}

/// One balanced term in a reaction equation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReactionTerm {
    pub coefficient: u32,
    pub formula: &'static str,
    pub state: State,
}

/// Reference conditions for a reaction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReactionConditions {
    /// Inclusive temperature range in degrees Celsius; `None` means ignition or
    /// an unspecified laboratory condition described by `method`/`note`.
    pub temperature_c: Option<(f64, f64)>,
    /// Inclusive pressure range in atmospheres; `None` means ambient/unspecified.
    pub pressure_atm: Option<(f64, f64)>,
    pub catalyst: Option<&'static str>,
    pub method: Option<&'static str>,
    pub note: &'static str,
}

/// Broad classification used for catalogue filtering.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReactionClass {
    Combustion,
    Synthesis,
    Decomposition,
    AcidBase,
    Redox,
    Electrolysis,
    Industrial,
    Organic,
    Biochemical,
}

/// A balanced reaction and its reference conditions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reaction {
    pub id: &'static str,
    pub name: &'static str,
    pub equation: &'static str,
    pub reactants: &'static [ReactionTerm],
    pub products: &'static [ReactionTerm],
    pub conditions: ReactionConditions,
    pub class: ReactionClass,
}

const fn term(coefficient: u32, formula: &'static str, state: State) -> ReactionTerm {
    ReactionTerm {
        coefficient,
        formula,
        state,
    }
}

const fn cond(
    temperature_c: Option<(f64, f64)>,
    pressure_atm: Option<(f64, f64)>,
    catalyst: Option<&'static str>,
    method: Option<&'static str>,
    note: &'static str,
) -> ReactionConditions {
    ReactionConditions {
        temperature_c,
        pressure_atm,
        catalyst,
        method,
        note,
    }
}

/// The curated reaction catalogue.
pub const COMMON_REACTIONS: &[Reaction] = &[
    Reaction {
        id: "combustion_methane",
        name: "Methane combustion",
        equation: "CH4(g) + 2O2(g) -> CO2(g) + 2H2O(g)",
        reactants: &[term(1, "CH4", State::Gas), term(2, "O2", State::Gas)],
        products: &[term(1, "CO2", State::Gas), term(2, "H2O", State::Gas)],
        conditions: cond(None, None, None, Some("ignition"), "complete combustion"),
        class: ReactionClass::Combustion,
    },
    Reaction {
        id: "combustion_ethanol",
        name: "Ethanol combustion",
        equation: "C2H5OH(l) + 3O2(g) -> 2CO2(g) + 3H2O(g)",
        reactants: &[term(1, "C2H5OH", State::Liquid), term(3, "O2", State::Gas)],
        products: &[term(2, "CO2", State::Gas), term(3, "H2O", State::Gas)],
        conditions: cond(None, None, None, Some("ignition"), "complete combustion"),
        class: ReactionClass::Combustion,
    },
    Reaction {
        id: "combustion_hydrogen",
        name: "Hydrogen combustion",
        equation: "2H2(g) + O2(g) -> 2H2O(g)",
        reactants: &[term(2, "H2", State::Gas), term(1, "O2", State::Gas)],
        products: &[term(2, "H2O", State::Gas)],
        conditions: cond(None, None, None, Some("ignition"), "oxyhydrogen flame"),
        class: ReactionClass::Combustion,
    },
    Reaction {
        id: "combustion_carbon",
        name: "Carbon combustion",
        equation: "C(s) + O2(g) -> CO2(g)",
        reactants: &[term(1, "C", State::Solid), term(1, "O2", State::Gas)],
        products: &[term(1, "CO2", State::Gas)],
        conditions: cond(None, None, None, Some("ignition"), "excess oxygen"),
        class: ReactionClass::Combustion,
    },
    Reaction {
        id: "combustion_carbon_monoxide",
        name: "Carbon monoxide combustion",
        equation: "2CO(g) + O2(g) -> 2CO2(g)",
        reactants: &[term(2, "CO", State::Gas), term(1, "O2", State::Gas)],
        products: &[term(2, "CO2", State::Gas)],
        conditions: cond(None, None, None, Some("ignition"), "blue flame"),
        class: ReactionClass::Combustion,
    },
    Reaction {
        id: "haber",
        name: "Haber-Bosch ammonia synthesis",
        equation: "N2(g) + 3H2(g) <=> 2NH3(g)",
        reactants: &[term(1, "N2", State::Gas), term(3, "H2", State::Gas)],
        products: &[term(2, "NH3", State::Gas)],
        conditions: cond(
            Some((400.0, 500.0)),
            Some((150.0, 200.0)),
            Some("Fe with K2O/Al2O3 promoters"),
            Some("Haber-Bosch"),
            "exothermic equilibrium",
        ),
        class: ReactionClass::Industrial,
    },
    Reaction {
        id: "contact_process",
        name: "Contact process sulfur dioxide oxidation",
        equation: "2SO2(g) + O2(g) <=> 2SO3(g)",
        reactants: &[term(2, "SO2", State::Gas), term(1, "O2", State::Gas)],
        products: &[term(2, "SO3", State::Gas)],
        conditions: cond(
            Some((400.0, 450.0)),
            Some((1.0, 2.0)),
            Some("V2O5"),
            Some("contact process"),
            "exothermic equilibrium",
        ),
        class: ReactionClass::Industrial,
    },
    Reaction {
        id: "ostwald",
        name: "Ostwald ammonia oxidation",
        equation: "4NH3(g) + 5O2(g) -> 4NO(g) + 6H2O(g)",
        reactants: &[term(4, "NH3", State::Gas), term(5, "O2", State::Gas)],
        products: &[term(4, "NO", State::Gas), term(6, "H2O", State::Gas)],
        conditions: cond(
            Some((850.0, 900.0)),
            Some((1.0, 2.0)),
            Some("Pt/Rh gauze"),
            Some("Ostwald process"),
            "catalytic oxidation",
        ),
        class: ReactionClass::Industrial,
    },
    Reaction {
        id: "steam_reforming",
        name: "Steam methane reforming",
        equation: "CH4(g) + H2O(g) <=> CO(g) + 3H2(g)",
        reactants: &[term(1, "CH4", State::Gas), term(1, "H2O", State::Gas)],
        products: &[term(1, "CO", State::Gas), term(3, "H2", State::Gas)],
        conditions: cond(
            Some((700.0, 1100.0)),
            Some((3.0, 25.0)),
            Some("Ni"),
            Some("steam reforming"),
            "endothermic",
        ),
        class: ReactionClass::Industrial,
    },
    Reaction {
        id: "water_gas_shift",
        name: "Water-gas shift",
        equation: "CO(g) + H2O(g) <=> CO2(g) + H2(g)",
        reactants: &[term(1, "CO", State::Gas), term(1, "H2O", State::Gas)],
        products: &[term(1, "CO2", State::Gas), term(1, "H2", State::Gas)],
        conditions: cond(
            Some((200.0, 450.0)),
            Some((1.0, 30.0)),
            Some("Fe3O4/Cr2O3 or Cu/ZnO/Al2O3"),
            Some("water-gas shift"),
            "exothermic equilibrium",
        ),
        class: ReactionClass::Industrial,
    },
    Reaction {
        id: "lime_kiln",
        name: "Lime kiln calcination",
        equation: "CaCO3(s) -> CaO(s) + CO2(g)",
        reactants: &[term(1, "CaCO3", State::Solid)],
        products: &[term(1, "CaO", State::Solid), term(1, "CO2", State::Gas)],
        conditions: cond(
            Some((900.0, 1000.0)),
            None,
            None,
            Some("lime kiln"),
            "endothermic; high-temperature calcination",
        ),
        class: ReactionClass::Decomposition,
    },
    Reaction {
        id: "kclo3_decomposition",
        name: "Potassium chlorate decomposition",
        equation: "2KClO3(s) -> 2KCl(s) + 3O2(g)",
        reactants: &[term(2, "KClO3", State::Solid)],
        products: &[term(2, "KCl", State::Solid), term(3, "O2", State::Gas)],
        conditions: cond(
            Some((200.0, 300.0)),
            None,
            Some("MnO2"),
            Some("heating"),
            "oxygen source; strong oxidizer",
        ),
        class: ReactionClass::Decomposition,
    },
    Reaction {
        id: "kmno4_decomposition",
        name: "Potassium permanganate decomposition",
        equation: "2KMnO4(s) -> K2MnO4(s) + MnO2(s) + O2(g)",
        reactants: &[term(2, "KMnO4", State::Solid)],
        products: &[
            term(1, "K2MnO4", State::Solid),
            term(1, "MnO2", State::Solid),
            term(1, "O2", State::Gas),
        ],
        conditions: cond(
            Some((200.0, 250.0)),
            None,
            None,
            Some("heating"),
            "oxygen source",
        ),
        class: ReactionClass::Decomposition,
    },
    Reaction {
        id: "nahco3_decomposition",
        name: "Sodium bicarbonate decomposition",
        equation: "2NaHCO3(s) -> Na2CO3(s) + H2O(g) + CO2(g)",
        reactants: &[term(2, "NaHCO3", State::Solid)],
        products: &[
            term(1, "Na2CO3", State::Solid),
            term(1, "H2O", State::Gas),
            term(1, "CO2", State::Gas),
        ],
        conditions: cond(
            Some((100.0, 150.0)),
            None,
            None,
            Some("heating"),
            "baking soda decomposition",
        ),
        class: ReactionClass::Decomposition,
    },
    Reaction {
        id: "h2o2_decomposition",
        name: "Hydrogen peroxide decomposition",
        equation: "2H2O2(l) -> 2H2O(l) + O2(g)",
        reactants: &[term(2, "H2O2", State::Liquid)],
        products: &[term(2, "H2O", State::Liquid), term(1, "O2", State::Gas)],
        conditions: cond(
            Some((20.0, 25.0)),
            None,
            Some("MnO2"),
            Some("catalysis"),
            "strong oxidizer",
        ),
        class: ReactionClass::Decomposition,
    },
    Reaction {
        id: "ammonium_nitrate_decomposition",
        name: "Ammonium nitrate decomposition",
        equation: "NH4NO3(s) -> N2O(g) + 2H2O(g)",
        reactants: &[term(1, "NH4NO3", State::Solid)],
        products: &[term(1, "N2O", State::Gas), term(2, "H2O", State::Gas)],
        conditions: cond(
            Some((200.0, 250.0)),
            None,
            None,
            Some("heating"),
            "hazardous at high temperature",
        ),
        class: ReactionClass::Decomposition,
    },
    Reaction {
        id: "calcium_carbonate_acid",
        name: "Calcium carbonate with hydrochloric acid",
        equation: "CaCO3(s) + 2HCl(aq) -> CaCl2(aq) + H2O(l) + CO2(g)",
        reactants: &[
            term(1, "CaCO3", State::Solid),
            term(2, "HCl", State::Aqueous),
        ],
        products: &[
            term(1, "CaCl2", State::Aqueous),
            term(1, "H2O", State::Liquid),
            term(1, "CO2", State::Gas),
        ],
        conditions: cond(
            Some((20.0, 25.0)),
            None,
            None,
            Some("acid"),
            "effervescence",
        ),
        class: ReactionClass::AcidBase,
    },
    Reaction {
        id: "neutralization_hcl_naoh",
        name: "Hydrochloric acid neutralization",
        equation: "HCl(aq) + NaOH(aq) -> NaCl(aq) + H2O(l)",
        reactants: &[
            term(1, "HCl", State::Aqueous),
            term(1, "NaOH", State::Aqueous),
        ],
        products: &[
            term(1, "NaCl", State::Aqueous),
            term(1, "H2O", State::Liquid),
        ],
        conditions: cond(
            Some((20.0, 25.0)),
            None,
            None,
            Some("aqueous"),
            "exothermic neutralization",
        ),
        class: ReactionClass::AcidBase,
    },
    Reaction {
        id: "zinc_acid",
        name: "Zinc with hydrochloric acid",
        equation: "Zn(s) + 2HCl(aq) -> ZnCl2(aq) + H2(g)",
        reactants: &[term(1, "Zn", State::Solid), term(2, "HCl", State::Aqueous)],
        products: &[term(1, "ZnCl2", State::Aqueous), term(1, "H2", State::Gas)],
        conditions: cond(
            Some((20.0, 25.0)),
            None,
            None,
            Some("aqueous acid"),
            "hydrogen evolution",
        ),
        class: ReactionClass::Redox,
    },
    Reaction {
        id: "iron_acid",
        name: "Iron with dilute hydrochloric acid",
        equation: "Fe(s) + 2HCl(aq) -> FeCl2(aq) + H2(g)",
        reactants: &[term(1, "Fe", State::Solid), term(2, "HCl", State::Aqueous)],
        products: &[term(1, "FeCl2", State::Aqueous), term(1, "H2", State::Gas)],
        conditions: cond(
            Some((20.0, 25.0)),
            None,
            None,
            Some("dilute acid"),
            "Fe(II) product",
        ),
        class: ReactionClass::Redox,
    },
    Reaction {
        id: "copper_nitric_concentrated",
        name: "Copper with concentrated nitric acid",
        equation: "Cu(s) + 4HNO3(aq) -> Cu(NO3)2(aq) + 2NO2(g) + 2H2O(l)",
        reactants: &[term(1, "Cu", State::Solid), term(4, "HNO3", State::Aqueous)],
        products: &[
            term(1, "Cu(NO3)2", State::Aqueous),
            term(2, "NO2", State::Gas),
            term(2, "H2O", State::Liquid),
        ],
        conditions: cond(
            Some((20.0, 30.0)),
            None,
            None,
            Some("concentrated nitric acid"),
            "brown nitrogen dioxide",
        ),
        class: ReactionClass::Redox,
    },
    Reaction {
        id: "copper_nitric_dilute",
        name: "Copper with dilute nitric acid",
        equation: "3Cu(s) + 8HNO3(aq) -> 3Cu(NO3)2(aq) + 2NO(g) + 4H2O(l)",
        reactants: &[term(3, "Cu", State::Solid), term(8, "HNO3", State::Aqueous)],
        products: &[
            term(3, "Cu(NO3)2", State::Aqueous),
            term(2, "NO", State::Gas),
            term(4, "H2O", State::Liquid),
        ],
        conditions: cond(
            Some((20.0, 30.0)),
            None,
            None,
            Some("dilute nitric acid"),
            "colorless nitric oxide",
        ),
        class: ReactionClass::Redox,
    },
    Reaction {
        id: "thermite",
        name: "Aluminothermic iron oxide reduction",
        equation: "Fe2O3(s) + 2Al(s) -> Al2O3(s) + 2Fe(l)",
        reactants: &[term(1, "Fe2O3", State::Solid), term(2, "Al", State::Solid)],
        products: &[term(1, "Al2O3", State::Solid), term(2, "Fe", State::Liquid)],
        conditions: cond(
            None,
            None,
            None,
            Some("ignition"),
            "exothermic; molten iron product",
        ),
        class: ReactionClass::Redox,
    },
    Reaction {
        id: "sodium_water",
        name: "Sodium with water",
        equation: "2Na(s) + 2H2O(l) -> 2NaOH(aq) + H2(g)",
        reactants: &[term(2, "Na", State::Solid), term(2, "H2O", State::Liquid)],
        products: &[term(2, "NaOH", State::Aqueous), term(1, "H2", State::Gas)],
        conditions: cond(
            Some((20.0, 25.0)),
            None,
            None,
            Some("aqueous"),
            "vigorous; hazardous",
        ),
        class: ReactionClass::Redox,
    },
    Reaction {
        id: "calcium_water",
        name: "Calcium with water",
        equation: "Ca(s) + 2H2O(l) -> Ca(OH)2(aq) + H2(g)",
        reactants: &[term(1, "Ca", State::Solid), term(2, "H2O", State::Liquid)],
        products: &[
            term(1, "Ca(OH)2", State::Aqueous),
            term(1, "H2", State::Gas),
        ],
        conditions: cond(
            Some((20.0, 25.0)),
            None,
            None,
            Some("aqueous"),
            "hydrogen evolution",
        ),
        class: ReactionClass::Redox,
    },
    Reaction {
        id: "quicklime_slaking",
        name: "Quicklime slaking",
        equation: "CaO(s) + H2O(l) -> Ca(OH)2(aq)",
        reactants: &[term(1, "CaO", State::Solid), term(1, "H2O", State::Liquid)],
        products: &[term(1, "Ca(OH)2", State::Aqueous)],
        conditions: cond(
            Some((20.0, 25.0)),
            None,
            None,
            Some("aqueous"),
            "strongly exothermic",
        ),
        class: ReactionClass::Synthesis,
    },
    Reaction {
        id: "limewater_co2",
        name: "Limewater carbon dioxide test",
        equation: "Ca(OH)2(aq) + CO2(g) -> CaCO3(s) + H2O(l)",
        reactants: &[
            term(1, "Ca(OH)2", State::Aqueous),
            term(1, "CO2", State::Gas),
        ],
        products: &[
            term(1, "CaCO3", State::Solid),
            term(1, "H2O", State::Liquid),
        ],
        conditions: cond(
            Some((20.0, 25.0)),
            None,
            None,
            Some("aqueous"),
            "milky precipitate",
        ),
        class: ReactionClass::AcidBase,
    },
    Reaction {
        id: "electrolysis_water",
        name: "Water electrolysis",
        equation: "2H2O(l) -> 2H2(g) + O2(g)",
        reactants: &[term(2, "H2O", State::Liquid)],
        products: &[term(2, "H2", State::Gas), term(1, "O2", State::Gas)],
        conditions: cond(
            Some((25.0, 80.0)),
            Some((1.0, 1.0)),
            None,
            Some("electrolysis"),
            "2:1 hydrogen/oxygen volume ratio",
        ),
        class: ReactionClass::Electrolysis,
    },
    Reaction {
        id: "chlor_alkali",
        name: "Chlor-alkali electrolysis",
        equation: "2NaCl(aq) + 2H2O(l) -> 2NaOH(aq) + H2(g) + Cl2(g)",
        reactants: &[
            term(2, "NaCl", State::Aqueous),
            term(2, "H2O", State::Liquid),
        ],
        products: &[
            term(2, "NaOH", State::Aqueous),
            term(1, "H2", State::Gas),
            term(1, "Cl2", State::Gas),
        ],
        conditions: cond(
            Some((25.0, 80.0)),
            None,
            None,
            Some("brine electrolysis"),
            "chlorine and hydrogen evolution",
        ),
        class: ReactionClass::Electrolysis,
    },
    Reaction {
        id: "downs_cell",
        name: "Downs cell molten sodium chloride electrolysis",
        equation: "2NaCl(l) -> 2Na(l) + Cl2(g)",
        reactants: &[term(2, "NaCl", State::Liquid)],
        products: &[term(2, "Na", State::Liquid), term(1, "Cl2", State::Gas)],
        conditions: cond(
            Some((800.0, 850.0)),
            Some((1.0, 1.0)),
            None,
            Some("molten-salt electrolysis"),
            "molten NaCl electrolyte",
        ),
        class: ReactionClass::Electrolysis,
    },
    Reaction {
        id: "photosynthesis",
        name: "Photosynthesis",
        equation: "6CO2(g) + 6H2O(l) -> C6H12O6(aq) + 6O2(g)",
        reactants: &[term(6, "CO2", State::Gas), term(6, "H2O", State::Liquid)],
        products: &[
            term(1, "C6H12O6", State::Aqueous),
            term(6, "O2", State::Gas),
        ],
        conditions: cond(
            Some((20.0, 30.0)),
            None,
            Some("chlorophyll"),
            Some("light"),
            "green-plant photosynthesis",
        ),
        class: ReactionClass::Biochemical,
    },
    Reaction {
        id: "fermentation_glucose",
        name: "Glucose fermentation",
        equation: "C6H12O6(aq) -> 2C2H5OH(aq) + 2CO2(g)",
        reactants: &[term(1, "C6H12O6", State::Aqueous)],
        products: &[
            term(2, "C2H5OH", State::Aqueous),
            term(2, "CO2", State::Gas),
        ],
        conditions: cond(
            Some((30.0, 37.0)),
            None,
            Some("yeast enzymes"),
            Some("fermentation"),
            "anaerobic",
        ),
        class: ReactionClass::Biochemical,
    },
    Reaction {
        id: "esterification",
        name: "Ethyl acetate esterification",
        equation: "CH3COOH(l) + C2H5OH(l) <=> CH3COOC2H5(l) + H2O(l)",
        reactants: &[
            term(1, "CH3COOH", State::Liquid),
            term(1, "C2H5OH", State::Liquid),
        ],
        products: &[
            term(1, "CH3COOC2H5", State::Liquid),
            term(1, "H2O", State::Liquid),
        ],
        conditions: cond(
            Some((80.0, 100.0)),
            None,
            Some("concentrated H2SO4"),
            Some("reflux"),
            "acid-catalyzed equilibrium",
        ),
        class: ReactionClass::Organic,
    },
    Reaction {
        id: "saponification",
        name: "Ethyl acetate saponification",
        equation: "CH3COOC2H5(l) + NaOH(aq) -> CH3COONa(aq) + C2H5OH(aq)",
        reactants: &[
            term(1, "CH3COOC2H5", State::Liquid),
            term(1, "NaOH", State::Aqueous),
        ],
        products: &[
            term(1, "CH3COONa", State::Aqueous),
            term(1, "C2H5OH", State::Aqueous),
        ],
        conditions: cond(
            Some((70.0, 90.0)),
            None,
            None,
            Some("heating"),
            "base hydrolysis",
        ),
        class: ReactionClass::Organic,
    },
    Reaction {
        id: "blast_furnace",
        name: "Blast furnace iron oxide reduction",
        equation: "Fe2O3(s) + 3CO(g) -> 2Fe(l) + 3CO2(g)",
        reactants: &[term(1, "Fe2O3", State::Solid), term(3, "CO", State::Gas)],
        products: &[term(2, "Fe", State::Liquid), term(3, "CO2", State::Gas)],
        conditions: cond(
            Some((1000.0, 1200.0)),
            None,
            None,
            Some("blast furnace"),
            "coke-derived CO reducing agent",
        ),
        class: ReactionClass::Industrial,
    },
    Reaction {
        id: "urea_synthesis",
        name: "Urea synthesis",
        equation: "2NH3(g) + CO2(g) -> NH2CONH2(l) + H2O(l)",
        reactants: &[term(2, "NH3", State::Gas), term(1, "CO2", State::Gas)],
        products: &[
            term(1, "NH2CONH2", State::Liquid),
            term(1, "H2O", State::Liquid),
        ],
        conditions: cond(
            Some((150.0, 200.0)),
            Some((150.0, 250.0)),
            None,
            Some("urea process"),
            "high-pressure synthesis",
        ),
        class: ReactionClass::Industrial,
    },
    Reaction {
        id: "so3_hydration",
        name: "Sulfur trioxide hydration",
        equation: "SO3(g) + H2O(l) -> H2SO4(l)",
        reactants: &[term(1, "SO3", State::Gas), term(1, "H2O", State::Liquid)],
        products: &[term(1, "H2SO4", State::Liquid)],
        conditions: cond(
            Some((20.0, 60.0)),
            None,
            None,
            Some("acid absorption"),
            "strongly exothermic",
        ),
        class: ReactionClass::Synthesis,
    },
    Reaction {
        id: "no_oxidation",
        name: "Nitric oxide air oxidation",
        equation: "2NO(g) + O2(g) -> 2NO2(g)",
        reactants: &[term(2, "NO", State::Gas), term(1, "O2", State::Gas)],
        products: &[term(2, "NO2", State::Gas)],
        conditions: cond(
            Some((20.0, 50.0)),
            None,
            None,
            Some("air oxidation"),
            "brown nitrogen dioxide",
        ),
        class: ReactionClass::Synthesis,
    },
    Reaction {
        id: "no2_water",
        name: "Nitrogen dioxide absorption in water",
        equation: "3NO2(g) + H2O(l) -> 2HNO3(aq) + NO(g)",
        reactants: &[term(3, "NO2", State::Gas), term(1, "H2O", State::Liquid)],
        products: &[term(2, "HNO3", State::Aqueous), term(1, "NO", State::Gas)],
        conditions: cond(
            Some((20.0, 40.0)),
            None,
            None,
            Some("absorption"),
            "nitric acid formation",
        ),
        class: ReactionClass::Redox,
    },
    Reaction {
        id: "aluminum_oxygen",
        name: "Aluminum combustion",
        equation: "4Al(s) + 3O2(g) -> 2Al2O3(s)",
        reactants: &[term(4, "Al", State::Solid), term(3, "O2", State::Gas)],
        products: &[term(2, "Al2O3", State::Solid)],
        conditions: cond(None, None, None, Some("ignition"), "bright white flame"),
        class: ReactionClass::Combustion,
    },
    Reaction {
        id: "magnesium_oxygen",
        name: "Magnesium combustion",
        equation: "2Mg(s) + O2(g) -> 2MgO(s)",
        reactants: &[term(2, "Mg", State::Solid), term(1, "O2", State::Gas)],
        products: &[term(2, "MgO", State::Solid)],
        conditions: cond(None, None, None, Some("ignition"), "intense white light"),
        class: ReactionClass::Combustion,
    },
];

/// Number of reactions in the curated catalogue.
pub fn reaction_count() -> usize {
    COMMON_REACTIONS.len()
}

/// Look up one reaction by its stable identifier.
pub fn reaction_by_id(id: &str) -> Option<&'static Reaction> {
    COMMON_REACTIONS.iter().find(|reaction| reaction.id == id)
}

/// Reactions in which `formula` appears as a reactant or product.
pub fn reactions_containing(formula: &str) -> Vec<&'static Reaction> {
    COMMON_REACTIONS
        .iter()
        .filter(|reaction| {
            reaction
                .reactants
                .iter()
                .chain(reaction.products.iter())
                .any(|term| term.formula == formula)
        })
        .collect()
}

/// Reactions belonging to one class.
pub fn reactions_by_class(class: ReactionClass) -> Vec<&'static Reaction> {
    COMMON_REACTIONS
        .iter()
        .filter(|reaction| reaction.class == class)
        .collect()
}

/// Molar extent of one reactant: `xi = n/coefficient`.
pub fn reaction_extent(amount_moles: f64, coefficient: u32) -> Option<f64> {
    if !amount_moles.is_finite() || amount_moles < 0.0 || coefficient == 0 {
        return None;
    }
    let value = amount_moles / coefficient as f64;
    value.is_finite().then_some(value)
}

/// Index of the limiting reactant when reactants are ordered with coefficients.
pub fn limiting_reagent_index(reactant_moles: &[f64], coefficients: &[u32]) -> Option<usize> {
    if reactant_moles.is_empty() || reactant_moles.len() != coefficients.len() {
        return None;
    }
    let mut best_index = None;
    let mut best_extent = f64::INFINITY;
    for (index, (moles, coefficient)) in reactant_moles.iter().zip(coefficients.iter()).enumerate()
    {
        let extent = reaction_extent(*moles, *coefficient)?;
        if extent < best_extent {
            best_extent = extent;
            best_index = Some(index);
        }
    }
    best_index
}

/// Smallest reaction extent among the supplied reactants.
pub fn limiting_extent(reactant_moles: &[f64], coefficients: &[u32]) -> Option<f64> {
    let index = limiting_reagent_index(reactant_moles, coefficients)?;
    reaction_extent(reactant_moles[index], coefficients[index])
}

/// Moles of a product from the reaction extent and its coefficient.
pub fn product_moles(product_coefficient: u32, extent: f64) -> Option<f64> {
    if product_coefficient == 0 || !extent.is_finite() || extent < 0.0 {
        return None;
    }
    let value = product_coefficient as f64 * extent;
    value.is_finite().then_some(value)
}

/// Moles of a reactant consumed at the reaction extent.
pub fn reactant_moles(reactant_coefficient: u32, extent: f64) -> Option<f64> {
    if reactant_coefficient == 0 || !extent.is_finite() || extent < 0.0 {
        return None;
    }
    let value = reactant_coefficient as f64 * extent;
    value.is_finite().then_some(value)
}
