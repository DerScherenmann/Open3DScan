//! Offline only. stdin records: eye u8, packet length u16 LE, one complete UVC transfer.
use scan_driver::rle::extract_gray8_from_rle;
use scan_driver::transport::raptor_bulk::{Ir1Assembler, ir2::Decoder};
use std::io::{self, IsTerminal, Read, Write};

#[path = "virtual_raptor/adaptive.rs"]
mod adaptive;

fn main() -> io::Result<()> {
    let binary = std::env::args().any(|arg| arg == "--ir2-gray");
    if binary && (io::stdout().is_terminal() || std::env::args().any(|a| a == "--adaptive")) {
        return Err(io::Error::other(
            "pipe --ir2-gray alone to the comparison tool",
        ));
    }
    let mut input = io::stdin().lock();
    let mut eyes = [Ir1Assembler::default(), Ir1Assembler::default()];
    let mut decoder = Decoder::default();
    let mut recovery = std::env::args()
        .any(|arg| arg == "--adaptive")
        .then(adaptive::Recovery::default);
    let mut left = None;
    let mut record = [0; 3];
    let mut buf = [0; 12288];
    while input.read(&mut record[..1])? != 0 {
        input.read_exact(&mut record[1..])?;
        let eye = record[0] as usize;
        let size = u16::from_le_bytes([record[1], record[2]]) as usize;
        if eye > 1 || !(12..=buf.len()).contains(&size) {
            return Err(io::Error::from(io::ErrorKind::InvalidData));
        }
        input.read_exact(&mut buf[..size])?;
        let pts = u32::from_le_bytes(buf[2..6].try_into().unwrap());
        let pixels = match eyes[eye].push(&buf[..size]) {
            Ok(None) => continue,
            Ok(Some(raw)) if eye == 0 => extract_gray8_from_rle(raw, 1920, 1200),
            Ok(Some(raw)) if recovery.is_some() => {
                let reference = left.take().filter(|(p, _)| *p == pts);
                recovery.as_mut().unwrap().observe(
                    raw,
                    pts,
                    reference
                        .as_ref()
                        .map(|(_, img): &(u32, Vec<u8>)| img.as_slice()),
                );
                continue;
            }
            Ok(Some(raw)) => decoder.decode(raw, pts),
            Err(fault) => {
                if eye == 1 {
                    decoder.reset();
                    if let Some(state) = &mut recovery {
                        state.fault();
                    }
                }
                Err(format!("{fault:?}"))
            }
        };
        if binary {
            let gray = pixels.map_err(io::Error::other)?;
            if eye == 1 {
                io::stdout().lock().write_all(&gray)?;
            }
            continue;
        }
        match pixels {
            Ok(gray) if eye == 0 && recovery.is_some() => left = Some((pts, gray)),
            Ok(gray) => {
                let x = gray[..1920].iter().position(|&v| v > 160).unwrap_or(1920);
                let pending = if eye == 1 {
                    decoder.pending_blocks()
                } else {
                    0
                };
                println!("eye={eye} pts={pts} x={x} pending={pending}");
            }
            Err(reason) => println!("eye={eye} pts={pts} reject={reason}"),
        }
    }
    Ok(())
}
