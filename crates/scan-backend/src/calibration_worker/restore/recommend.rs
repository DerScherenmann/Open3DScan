//! Advisory planning only. A replacement in the same slot adds no second view.
use super::CapturedPoseSummary;
use scan_cal::calibrate_solve::coverage::DepthSupport;

struct Target {
    slot: usize,
    distance: f64,
    gap: f64,
    lines: Vec<usize>,
}

fn median(values: &mut [f64]) -> f64 {
    values.sort_unstable_by(f64::total_cmp);
    (values[(values.len() - 1) / 2] + values[values.len() / 2]) * 0.5
}

// Rank uncovered pose-sheet pairs. Equal sheet weight prevents a long
// stripe from deciding the order. The gap is not a requested camera movement.
fn target(
    slot: usize,
    distance: f64,
    lines: impl IntoIterator<Item = u8>,
    hits: &[Option<DepthSupport>],
) -> Option<Target> {
    if !(0. < distance && distance.is_finite()) {
        return None;
    }
    let mut sheets = [const { Vec::new() }; 7];
    let mut covered = [false; 7];
    for (line, hit) in lines.into_iter().zip(hits) {
        let Some(hit) = hit else { continue };
        let i = usize::from(line);
        *covered.get_mut(i)? |= hit.inside_other_ranges > 0;
        if let Some((_, gap)) = hit.nearest {
            sheets[i].push(gap);
        }
    }
    let mut lines = Vec::new();
    let mut gaps = Vec::new();
    for (i, samples) in sheets.iter_mut().enumerate() {
        if !covered[i] && !samples.is_empty() {
            lines.push(i);
            gaps.push(median(samples));
        }
    }
    if gaps.is_empty() {
        return None;
    }
    Some(Target {
        slot,
        distance,
        gap: median(&mut gaps),
        lines,
    })
}

// Compare plate distances, not camera-frame Z or the nearest sample gap.
fn tilt_options(t: &Target) -> String {
    let mut options = Vec::new();
    let mut ranges = Vec::new();
    for spec in &super::GUIDED_POSES {
        if spec.target_tilt_axis.is_none() || spec.index == t.slot {
            continue;
        }
        if (spec.dist_min_mm..=spec.dist_max_mm).contains(&t.distance) {
            options.push((spec.index + 1).to_string());
        }
        let range = format!("{:.0}–{:.0} mm", spec.dist_min_mm, spec.dist_max_mm);
        if !ranges.contains(&range) {
            ranges.push(range);
        }
    }
    if !options.is_empty() {
        format!("andere Neigung: Pos. {}", options.join("/"))
    } else if !ranges.is_empty() {
        format!(
            "keine geführte Neigung: Abstand außerhalb {}",
            ranges.join(" oder ")
        )
    } else {
        "keine weitere geführte Neigung".into()
    }
}

fn guidance(mut targets: Vec<Target>) -> String {
    if targets.is_empty() {
        return String::new();
    }
    targets.sort_by(|a, b| b.gap.total_cmp(&a.gap).then(a.slot.cmp(&b.slot)));
    let views = targets
        .iter()
        .map(|t| {
            let ids = t
                .lines
                .iter()
                .map(usize::to_string)
                .collect::<Vec<_>>()
                .join(", ");
            format!(
                "Pos. {} (ca. {:.0} mm; Laser-ID {ids}) – {}",
                t.slot + 1,
                t.distance,
                tilt_options(t)
            )
        })
        .collect::<Vec<_>>()
        .join(", ");
    format!(
        " Linien ohne Tiefenüberlappung, nach Tiefenlücke sortiert. Mögliche Neigungen beim gemessenen Plattenabstand: {views}. Der Assistent speichert derzeit neun Positionen. Wiederholen ersetzt die jeweilige Aufnahme."
    )
}

pub(super) fn plan(
    summaries: &[Option<CapturedPoseSummary>],
    poses: &[Vec<u8>],
    support: &[Vec<Option<DepthSupport>>],
) -> String {
    if summaries.iter().flatten().count() != poses.len() || poses.len() != support.len() {
        return String::new();
    }
    let mut targets = Vec::new();
    for ((summary, pose), hits) in summaries.iter().flatten().zip(poses).zip(support) {
        if hits.len() != pose.len() {
            return String::new();
        }
        let lines = pose.iter().copied();
        if let Some(t) = target(summary.slot_index, summary.distance_mm, lines, hits) {
            targets.push(t);
        }
    }
    guidance(targets)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guidance_does_not_request_unreachable_tilt_at_flat_extremes() {
        let suggest = |slot, distance| {
            guidance(vec![Target {
                slot,
                distance,
                gap: 7.,
                lines: vec![1],
            }])
        };
        for (slot, distance) in [(0, 205.), (4, 366.)] {
            let msg = suggest(slot, distance);
            assert!(msg.contains("außerhalb 235–335 mm"), "{msg}");
            assert!(!msg.contains("Neigung prüfen"));
        }
        assert!(suggest(2, 290.).contains("Neigung: Pos. 6/7/8/9"));
        assert!(suggest(5, 335.).contains("Neigung: Pos. 7/8/9"));
        assert!(suggest(8, 235.).contains("Neigung: Pos. 6/7/8"));
    }

    #[test]
    fn one_covered_line_does_not_hide_uncovered_outer_lines() {
        let hit = |n, d| {
            Some(DepthSupport {
                z_mm: 300.,
                inside_other_ranges: n,
                nearest: Some((0, d)),
            })
        };
        let hits = [hit(0, 3.), hit(1, 0.), hit(0, 50.), hit(0, 7.), None];
        let t = target(4, 310., [0, 3, 3, 6, 1], &hits).unwrap();
        assert_eq!(t.gap, 5.);
        assert!(guidance(vec![t]).contains("Pos. 5 (ca. 310 mm; Laser-ID 0, 6)"));
    }

    #[test]
    fn priority_balances_sheets_and_preserves_slot_numbers() {
        let mut a = vec![(0, 40.); 20];
        a.extend([(1, 2.), (2, 4.)]);
        let b = [(0, 7.), (0, 9.)];
        let gap = |d| DepthSupport {
            z_mm: 300.,
            inside_other_ranges: 0,
            nearest: Some((0, d)),
        };
        let mut targets = Vec::new();
        for (slot, values) in [(0, a.as_slice()), (4, b.as_slice())] {
            let hits = values
                .iter()
                .map(|&(_, d)| Some(gap(d)))
                .collect::<Vec<_>>();
            targets.push(target(slot, 310., values.iter().map(|v| v.0), &hits).unwrap());
        }
        assert_eq!(targets[0].gap, 4.);
        assert_eq!(targets[1].gap, 8.);
        let msg = guidance(targets);
        assert!(msg.find("Pos. 5").unwrap() < msg.find("Pos. 1").unwrap());
        assert!(msg.contains("310 mm"));
    }

    #[test]
    fn no_invented_gap_or_overwrite_for_unknown_or_covered_slots() {
        let mut h = DepthSupport {
            z_mm: 200.,
            inside_other_ranges: 0,
            nearest: None,
        };
        assert!(target(2, 220., [0], &[Some(h)]).is_none());
        h.nearest = Some((1, 8.));
        h.inside_other_ranges = 1;
        assert!(target(2, 220., [0, 0], &[Some(h), None]).is_none());
        assert!(guidance(Vec::new()).is_empty());
    }
}
