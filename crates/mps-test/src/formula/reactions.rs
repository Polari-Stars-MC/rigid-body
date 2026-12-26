#[cfg(test)]
mod tests {
    use mps_formula::reactions::*;
    use std::collections::BTreeMap;

    fn parse_count(bytes: &[u8], position: &mut usize) -> u32 {
        let start = *position;
        while *position < bytes.len() && bytes[*position].is_ascii_digit() {
            *position += 1;
        }
        if start == *position {
            1
        } else {
            std::str::from_utf8(&bytes[start..*position])
                .expect("ASCII digits")
                .parse()
                .expect("valid count")
        }
    }

    fn parse_group(bytes: &[u8], position: &mut usize, counts: &mut BTreeMap<String, u32>) -> bool {
        while *position < bytes.len() {
            match bytes[*position] {
                b'(' | b'[' => {
                    let opening = bytes[*position];
                    *position += 1;
                    let mut inner = BTreeMap::new();
                    if !parse_group(bytes, position, &mut inner) || *position >= bytes.len() {
                        return false;
                    }
                    let closing = bytes[*position];
                    if !matches!((opening, closing), (b'(', b')') | (b'[', b']')) {
                        return false;
                    }
                    *position += 1;
                    let multiplier = parse_count(bytes, position);
                    for (element, count) in inner {
                        *counts.entry(element).or_insert(0) += count * multiplier;
                    }
                }
                b')' | b']' => return true,
                b'A'..=b'Z' => {
                    let start = *position;
                    *position += 1;
                    while *position < bytes.len() && bytes[*position].is_ascii_lowercase() {
                        *position += 1;
                    }
                    let element = std::str::from_utf8(&bytes[start..*position])
                        .expect("ASCII element")
                        .to_string();
                    let count = parse_count(bytes, position);
                    *counts.entry(element).or_insert(0) += count;
                }
                b' ' => *position += 1,
                _ => return false,
            }
        }
        true
    }

    fn atom_counts(formula: &str) -> BTreeMap<String, u32> {
        let bytes = formula.as_bytes();
        let mut position = 0;
        let mut counts = BTreeMap::new();
        assert!(parse_group(bytes, &mut position, &mut counts));
        assert_eq!(position, bytes.len());
        counts
    }

    #[test]
    fn curated_catalogue_is_stoichiometrically_balanced() {
        assert!(reaction_count() >= 40);
        for reaction in COMMON_REACTIONS {
            let mut reactants = BTreeMap::new();
            for term in reaction.reactants {
                for (element, count) in atom_counts(term.formula) {
                    *reactants.entry(element).or_insert(0) += count * term.coefficient;
                }
            }
            let mut products = BTreeMap::new();
            for term in reaction.products {
                for (element, count) in atom_counts(term.formula) {
                    *products.entry(element).or_insert(0) += count * term.coefficient;
                }
            }
            assert_eq!(
                reactants, products,
                "reaction {} is not balanced: {}",
                reaction.id, reaction.equation
            );
            assert!(!reaction.reactants.is_empty());
            assert!(!reaction.products.is_empty());
            assert!(reaction.equation.contains("->") || reaction.equation.contains("<=>"));
        }
    }

    #[test]
    fn lookup_and_conditions_are_exposed() {
        let haber = reaction_by_id("haber").expect("Haber reaction");
        assert_eq!(haber.class, ReactionClass::Industrial);
        assert_eq!(haber.conditions.temperature_c, Some((400.0, 500.0)));
        assert_eq!(haber.conditions.pressure_atm, Some((150.0, 200.0)));
        assert!(haber.conditions.catalyst.unwrap_or("").contains("Fe"));
        assert!(reaction_by_id("missing").is_none());

        let kclo3 = reaction_by_id("kclo3_decomposition").expect("chlorate reaction");
        assert_eq!(kclo3.conditions.temperature_c, Some((200.0, 300.0)));
        assert_eq!(kclo3.conditions.catalyst, Some("MnO2"));

        assert!(reactions_containing("H2O").len() >= 10);
        assert!(reactions_containing("C6H12O6").len() >= 2);
        assert_eq!(reactions_by_class(ReactionClass::Electrolysis).len(), 3);
    }

    #[test]
    fn limiting_reagent_and_extent_helpers_work() {
        assert!((reaction_extent(3.0, 2).unwrap() - 1.5).abs() < 1.0e-12);
        let index = limiting_reagent_index(&[1.0, 2.0], &[1, 3]).expect("valid reactants");
        assert_eq!(index, 1);
        let extent = limiting_extent(&[1.0, 2.0], &[1, 3]).expect("valid reactants");
        assert!((extent - 2.0 / 3.0).abs() < 1.0e-12);
        assert!((product_moles(2, extent).unwrap() - 4.0 / 3.0).abs() < 1.0e-12);
        assert!((reactant_moles(3, extent).unwrap() - 2.0).abs() < 1.0e-12);
        assert!(limiting_reagent_index(&[1.0], &[1, 2]).is_none());
    }
}
