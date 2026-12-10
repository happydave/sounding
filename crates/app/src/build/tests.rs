use super::*;

/// The shipped groups (5, 6, 5, 7, 4 entries) split after the third: 19 against 13. The split after the second ties
/// at 19 and loses to the left-heavy rule.
#[test]
fn the_shipped_groups_split_after_the_third() {
    assert_eq!(palette_column_split(&[5, 6, 5, 7, 4]), 3);
}

/// The split weighs groups, not counts them: one heavy group first goes left alone (11 against 4).
#[test]
fn a_heavy_first_group_goes_left_alone() {
    assert_eq!(palette_column_split(&[10, 1, 1]), 1);
}

/// Headers count: 4, 1, 1, 1, 1, 1, 1 splits after the third (9 against 8); by entries alone it would split after the
/// second (5 against 5).
#[test]
fn a_header_weighs_one_entry() {
    assert_eq!(palette_column_split(&[4, 1, 1, 1, 1, 1, 1]), 3);
}

/// One group stays whole in the left column; no groups split nowhere.
#[test]
fn a_single_group_stays_whole() {
    assert_eq!(palette_column_split(&[7]), 1);
    assert_eq!(palette_column_split(&[]), 0);
}
