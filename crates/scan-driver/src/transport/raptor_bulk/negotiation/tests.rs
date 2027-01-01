use super::*;
#[test]
#[ignore = "requires passive Raptor sysfs descriptors"]
fn cached_raptor_descriptors() {
    let data = std::fs::read(std::env::var_os("IR1_DESCRIPTORS").unwrap()).unwrap();
    let config = nusb::descriptors::ConfigurationDescriptor::new(&data[18..]).unwrap();
    assert!(supported(config.clone()));
    assert!(supported_eye(config, Eye::Right));
    for prefix in [
        &[11, 36, 6, 3][..],
        &[7, 5, 130, 2],
        &[14, 36, 1, 1, 2, 2, 130],
    ] {
        let mut bad = data[18..].to_vec();
        let offset = bad
            .windows(prefix.len())
            .rposition(|w| w == prefix)
            .unwrap();
        bad[offset + prefix.len() - 1] ^= 1;
        let cfg = ConfigurationDescriptor::new(&bad).unwrap();
        assert!(supported(cfg.clone()));
        assert!(!supported_eye(cfg, Eye::Right));
    }
    for (prefix, field) in [
        (&[13, 36, 1, 16, 1][..], 3),
        (&[11, 36, 6, 4], 3),
        (&[46, 36, 7, 5], 26),
        (&[7, 5, 129, 2], 5),
        (&[14, 36, 1, 1, 101, 3, 129], 6),
    ] {
        let mut bad = data[18..].to_vec();
        let offset = bad.windows(prefix.len()).position(|w| w == prefix).unwrap();
        bad[offset + field] ^= 1;
        assert!(
            !supported(ConfigurationDescriptor::new(&bad).unwrap()),
            "{prefix:?}"
        );
    }
}
#[test]
fn exact_probe_only() {
    let mut valid = [0u8; 34];
    valid[2..4].copy_from_slice(&[4, 5]);
    valid[4..8].copy_from_slice(&200000u32.to_le_bytes());
    valid[18..22].copy_from_slice(&4608000u32.to_le_bytes());
    valid[22..26].copy_from_slice(&12288u32.to_le_bytes());
    valid[33] = 7;
    for index in [2, 3, 4, 7, 18, 21, 22, 25, 34, 35, 36] {
        let mut calls = vec![];
        let mut answer = valid.to_vec();
        match index {
            34 => answer.truncate(26),
            35 => answer.push(0),
            36 => (),
            _ => answer[index] ^= 1,
        };
        let result = exchange(Eye::Left, |op| {
            calls.push(op);
            match op {
                Op::Get if calls.len() == 1 => Ok(vec![0; 34]),
                Op::Get => Ok(answer.clone()),
                Op::Probe(p) => {
                    assert_eq!(&p[..8], &[1, 0, 4, 5, 64, 13, 3, 0]);
                    Ok(vec![])
                }
                Op::Commit(p) => {
                    assert_eq!(p, valid);
                    Ok(vec![])
                }
            }
        });
        assert_eq!(result.is_ok(), index == 36);
        assert_eq!(calls.len(), if index == 36 { 4 } else { 3 });
    }
}
#[test]
fn no_retry_on_control_error() {
    for fail in 1..=3 {
        let mut n = 0;
        assert!(
            exchange(Eye::Left, |_| {
                n += 1;
                if n == fail {
                    Err(io::ErrorKind::TimedOut.into())
                } else {
                    Ok(vec![0; 34])
                }
            })
            .is_err()
        );
        assert_eq!(n, fail)
    }
}

#[test]
fn right_eye_never_commits_left_format() {
    let mut reply = vec![0; 34];
    let mut committed = false;
    let result = exchange(Eye::Right, |op| match op {
        Op::Get => Ok(reply.clone()),
        Op::Probe(p) => {
            assert_eq!(&p[2..4], &[3, 5]);
            reply.copy_from_slice(&p);
            reply[2] = 4;
            reply[18..22].copy_from_slice(&4608000u32.to_le_bytes());
            reply[22..26].copy_from_slice(&12288u32.to_le_bytes());
            Ok(vec![])
        }
        Op::Commit(_) => {
            committed = true;
            Ok(vec![])
        }
    });
    assert!(result.is_err() && !committed);
}
