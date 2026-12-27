//! Hardware setup is independent of the live session: access can fail before discovery.
mod probe;
mod installer;
mod wizard;
pub use wizard::Wizard;

pub fn normal_user(real: u32, effective: u32) -> bool {
    real != 0 && real == effective
}

/// Same read-only probe as the wizard; never starts the backend or opens a device.
pub fn diagnose() -> i32 {
    println!("Setup: {:?}", installer::action());
    match probe::scan() {
        Ok(devices) if devices.is_empty() => { println!("No CR-Scan Raptor detected"); 2 }
        Ok(devices) => {
            for d in &devices {
                println!("Raptor {} control={} runtime_status={} autosuspend_delay_ms={}", d.port,d.control,d.runtime,d.delay);
                for n in &d.nodes {println!("{} {:?}: {:?}", n.name, n.path, n.status);}
            }
            if devices.iter().all(probe::Report::ready) {0} else {3}
        }
        Err(e) => {eprintln!("USB: {e}"); 4}
    }
}

#[cfg(test)]
mod tests;
