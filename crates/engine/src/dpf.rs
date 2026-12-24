//! The particulate filter's differential pressure, which the firmware reads on AN11.
//!
//! With the sensor stuck at 0 kPa while the injectors fire at full load, the Astra's
//! original flash takes the filter for missing (P244A) within ten seconds and cuts the
//! fuel: to 10 mm³ from 51 at 3800 rpm.

/// The pressure drop, kPa, by the fresh air of the MAF, g/s: the car's medians in 10 g/s
/// bands on scanmatik-bench routes 66 to 109, 760,000 readings of DID 0x3273 [MED]. The
/// sensor reads whole kPa. One car, with its filter as it was.
pub const DROP: [(f64, f64); 12] = [
    (0.0, 0.0),
    (10.0, 1.0),
    (20.0, 2.0),
    (30.0, 2.5),
    (40.0, 4.0),
    (50.0, 6.0),
    (60.0, 8.0),
    (70.0, 10.0),
    (80.0, 11.5),
    (90.0, 15.0),
    (100.0, 17.0),
    (110.0, 20.0),
];

/// The filter's pressure drop, kPa, with `air` g/s through the engine; past the last band
/// it goes on at the last slope.
pub fn drop_kpa(air: f64) -> f64 {
    let t = DROP;
    let k = t.partition_point(|&(a, _)| a <= air).clamp(1, t.len() - 1);
    let ((a0, p0), (a1, p1)) = (t[k - 1], t[k]);
    (p0 + (p1 - p0) * (air - a0) / (a1 - a0)).max(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_rises_with_the_air() {
        assert_eq!(drop_kpa(0.0), 0.0);
        assert_eq!(drop_kpa(-5.0), 0.0);
        assert_eq!(drop_kpa(55.0), 7.0);
        assert_eq!(drop_kpa(110.0), 20.0);
        assert!((drop_kpa(120.0) - 23.0).abs() < 1e-9);
        assert!((0..150).all(|a| drop_kpa(a as f64 + 1.0) >= drop_kpa(a as f64)));
    }
}
