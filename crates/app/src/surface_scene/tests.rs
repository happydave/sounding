use super::*;

#[test]
fn unsettled_counts_in_flight_ready_and_missing_work() {
    let stats = StreamStats {
        live: 40,
        meshing: 2,
        ready: 3,
        uploaded: 6,
        missing: 5,
    };
    // Resident and uploaded chunks are settled work; the rest is not.
    assert_eq!(stats.unsettled(), 10);
    assert_eq!(StreamStats::default().unsettled(), 0);
}
