use super::*;

#[test]
fn reject_short_or_oversized_control_reply() {
    for size in [0, 9, 63, 65] {
        assert!(exact(vec![0; size]).is_err());
    }
    assert!(exact(vec![0; 64]).is_ok());
}

#[test]
fn shutdown_retries_all_critical_switches_but_latches_first_error() {
    let mut writes = Vec::new();
    let mut checks = 0;
    let result = verified_shutdown(
        Ok(()),
        |p| {
            writes.push(p);
            Err(io::ErrorKind::TimedOut.into())
        },
        || {
            checks += 1;
            if checks == 1 {
                Err(io::Error::other("still on"))
            } else {
                Ok(())
            }
        },
    );
    assert_eq!(writes, [151, 152, 3]);
    assert_eq!(checks, 2);
    assert!(result.unwrap_err().to_string().contains("still on"));
    verified_shutdown(Ok(()), |_| panic!(), || Ok(())).unwrap();
}

#[test]
fn startup_resets_stale_enable_and_requires_fresh_readback() {
    let state = std::cell::RefCell::new([0; 153]);
    state.borrow_mut()[3] = 1;
    let mut writes = Vec::new();
    let mut reads = Vec::new();
    initialize_off(
        |p, value| {
            writes.push((p, value));
            state.borrow_mut()[p as usize] = value;
            Ok(())
        },
        |p| {
            reads.push(p);
            Ok(state.borrow()[p as usize])
        },
    )
    .unwrap();
    assert_eq!(writes, [(151, 0), (152, 0), (3, 0)]);
    assert_eq!(reads, [3, 152, 151]);
}

#[test]
fn startup_refuses_stuck_switch_or_failed_transfer() {
    for stuck in [3, 152, 151] {
        assert!(initialize_off(|_, _| Ok(()), |p| Ok(i32::from(p == stuck))).is_err());
    }
    let mut attempted = Vec::new();
    assert!(
        initialize_off(
            |p, _| {
                attempted.push(p);
                Err(io::ErrorKind::TimedOut.into())
            },
            |_| Ok(0)
        )
        .is_err()
    );
    assert_eq!(attempted, [151, 152, 3]);
    assert!(initialize_off(|_, _| Ok(()), |_| Err(io::ErrorKind::TimedOut.into())).is_err());
}

#[test]
fn shutdown_checks_every_switch_even_on_failure() {
    let mut reads = Vec::new();
    let result = check_off(|prop| {
        reads.push(prop);
        Ok(i32::from(prop == 3))
    });
    assert!(result.is_err());
    assert_eq!(reads, [3, 152, 151]);
    assert!(check_off(|_| Ok(0)).is_ok());
    assert!(check_off(|_| Err(io::ErrorKind::TimedOut.into())).is_err());
}
