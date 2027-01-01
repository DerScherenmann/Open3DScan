//! Depth comparison on the same held-out rays, never on factory fallback sheets.
#[derive(Default)]
pub(super) struct PairedDepth {
    pub(super) counts: [usize; 7],
    pub(super) unpaired: [usize; 2],
    squares: [f64; 2],
}

impl PairedDepth {
    pub(super) fn observe(&mut self, plane: usize, errors: [Option<f64>; 2]) {
        match errors.map(|v| v.filter(|x| x.is_finite())) {
            [Some(a), Some(b)] => {
                self.counts[plane] += 1;
                self.squares[0] += a * a;
                self.squares[1] += b * b;
            }
            [Some(_), None] => self.unpaired[0] += 1,
            [None, Some(_)] => self.unpaired[1] += 1,
            _ => {}
        }
    }

    pub(super) fn rms(&self) -> Option<[f64; 2]> {
        let n = self.counts.iter().sum::<usize>();
        (n > 0).then(|| self.squares.map(|s| (s / n as f64).sqrt()))
    }
}

#[test]
fn laser_holdout_uses_identical_rays_not_equal_counts() {
    let mut audit = PairedDepth::default();
    audit.observe(0, [Some(9.), None]);
    audit.observe(0, [None, Some(0.)]);
    assert_eq!(audit.rms(), None);
    assert_eq!(audit.counts[0], 0);
    audit.observe(1, [Some(-0.1), Some(0.2)]);
    assert_eq!(audit.rms(), Some([0.1, 0.2]));
    assert_eq!(audit.counts[1], 1);
    assert_eq!(audit.unpaired, [1, 1]);
}
