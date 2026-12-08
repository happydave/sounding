/// Upper-0.001 (p = 0.001) chi-squared critical values for df 1..=32,
/// pinned literals (no stats dependency). Index 0 unused.
pub(crate) const CHI2_CRIT_P001: [f64; 33] = [
    f64::NAN,
    10.828,
    13.816,
    16.266,
    18.467,
    20.515,
    22.458,
    24.322,
    26.124,
    27.877,
    29.588,
    31.264,
    32.909,
    34.528,
    36.123,
    37.697,
    39.252,
    40.790,
    42.312,
    43.820,
    45.315,
    46.797,
    48.268,
    49.728,
    51.179,
    52.620,
    54.052,
    55.476,
    56.892,
    58.301,
    59.703,
    61.098,
    62.487,
];

/// Pearson chi-squared of `observed` against `expected` with the
/// standard validity rule: adjacent bins pooled left-to-right until the
/// pooled expected count reaches 5 (a trailing remainder folds into the
/// last pooled bin). Returns `(statistic, pooled degrees of freedom)`.
pub(crate) fn chi_squared(observed: &[u64], expected: &[u64]) -> (f64, usize) {
    assert_eq!(observed.len(), expected.len());
    let mut pooled: Vec<(f64, f64)> = Vec::new();
    let mut acc_o = 0.0;
    let mut acc_e = 0.0;
    for (&o, &e) in observed.iter().zip(expected) {
        acc_o += o as f64;
        acc_e += e as f64;
        if acc_e >= 5.0 {
            pooled.push((acc_o, acc_e));
            acc_o = 0.0;
            acc_e = 0.0;
        }
    }
    if acc_e > 0.0 || acc_o > 0.0 {
        if let Some(last) = pooled.last_mut() {
            last.0 += acc_o;
            last.1 += acc_e;
        } else {
            pooled.push((acc_o, acc_e));
        }
    }
    let stat = pooled
        .iter()
        .map(|&(o, e)| {
            if e > 0.0 {
                (o - e) * (o - e) / e
            } else {
                // Only reachable for a degenerate all-empty golden row.
                if o > 0.0 {
                    f64::INFINITY
                } else {
                    0.0
                }
            }
        })
        .sum();
    (stat, pooled.len().saturating_sub(1).max(1))
}
