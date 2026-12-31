//! CBR1 observations only: never feed temperatures into geometry.
use super::{CaptureTiming, RawRecord, Value, io, json};
use scan_cal::raptor_temperature::{CURRENT, temperatures};
use sha2::{Digest, Sha256};
use std::sync::mpsc::{self, Receiver, SyncSender, TryRecvError};

// Local policy, not a sensor specification. Bound age from the request,
// not just receipt (a delayed worker must not freshen an old reading).
const PERIOD_US: i64 = 1_000_000;
const MAX_AGE_US: i64 = 2_000_000;
type Reply = io::Result<Vec<u8>>;

#[derive(Clone)]
pub(crate) struct Sample {
    pub(super) requested: i64,
    pub(super) observed: i64,
    pub(super) raw: Vec<u8>,
}

#[derive(Default)]
pub(crate) struct Poller {
    next: i64,
    pending: Option<(i64, Receiver<Reply>)>,
    // A reply may be newer than the queued stereo frame.
    recent: [Option<Sample>; 2],
}

impl Poller {
    pub fn poll(&mut self, now: i64, request: impl FnOnce(SyncSender<Reply>) -> io::Result<()>) {
        if let Some((requested, rx)) = self.pending.take() {
            match rx.try_recv() {
                Ok(Ok(raw)) if temperatures(&raw).is_ok() && now >= requested => {
                    self.recent.rotate_right(1);
                    self.recent[0] = Some(Sample {
                        requested,
                        observed: now,
                        raw,
                    });
                }
                Err(TryRecvError::Empty) if now - requested < PERIOD_US => {
                    self.pending = Some((requested, rx));
                    return;
                }
                _ => {} // timeout, disconnected or invalid: age the previous sample
            }
        }
        if now >= self.next {
            self.next = now.saturating_add(PERIOD_US);
            let (tx, rx) = mpsc::sync_channel(1);
            if request(tx).is_ok() {
                self.pending = Some((now, rx));
            }
        }
    }

    pub fn for_pair(&self, pair: &super::Pair) -> Option<Sample> {
        let first = pair[0].1.host_receipt_us.min(pair[1].1.host_receipt_us);
        self.recent
            .iter()
            .flatten()
            .find(|s| s.observed <= first)
            .cloned()
    }
}

pub(crate) fn supported(firmware: &str) -> bool {
    scan_driver::orbbec_xu::OrbbecXuClient::parse_fw_version(firmware) == (1, 5, 9)
}

// Regenerate the entire acquisition descriptor from independent RAW records on
// read. The digest binds per-pose settings and binary evidence across records;
// it detects accidental substitution, not forgery by an author with write access.
pub(super) fn describe(
    meta: &Value,
    cal: &scan_cal::ScannerCalibration,
    frames: [&RawRecord; 2],
    times: [CaptureTiming; 2],
    sample: Option<&Sample>,
) -> io::Result<Value> {
    let bad = || io::Error::other("Inkonsistente CBR1-Aufnahmedaten");
    let session = &meta["session"];
    let firmware = session["firmware"].as_str().ok_or_else(bad)?;
    let exposure = meta["requested_exposure_us"]
        .as_u64()
        .filter(|v| (350..=9000).contains(v))
        .ok_or_else(bad)?;
    let gain = session["requested_gain"].as_u64().ok_or_else(bad)?;
    let power = session["requested_laser_power"].as_u64().ok_or_else(bad)?;
    let direct = times[0].uvc_pts.is_some();
    // Only profile-v3 changes CBR1 observations. Other negotiated precision
    // modes must not silently opt a legacy gray8 pose into profile refinement.
    let precision = &meta["driver_precision"];
    let profile = match (meta.get("laser_geometry"), precision.as_str()) {
        (Some(v), Some(super::PROFILE)) if v == super::PROFILE && direct => super::PROFILE,
        (None, Some("joint-v1" | "lines-v2")) if direct => "legacy-gray8",
        (None, None) if precision.is_null() => "legacy-gray8",
        _ => return Err(bad()),
    };
    if times[0].uvc_pts != times[1].uvc_pts || gain != 1000 || power > 255 {
        return Err(bad());
    }
    let mapping = cal.frame_mapping;
    let roles = if mapping.swap_cameras { [2, 1] } else { [1, 2] };
    if !meta["dot_quality"].is_null()
        && meta["dot_quality"]["transport_stream_for_cal_camera"] != json!(roles)
    {
        return Err(bad());
    }
    let active = scan_cal::capture::encode_active_calibration(cal);
    let mut digest = Sha256::new();
    digest.update(&active);
    if let Some(burst) = meta.get("burst") {
        digest.update(serde_json::to_vec(burst)?);
    }
    let mut eyes = Vec::new();
    for (r, t) in frames.into_iter().zip(times) {
        if t.stream != r.kind
            || t.sequence != r.sequence
            || t.transport_timestamp_us != r.timestamp_us
            || t.host_receipt_us < 0
        {
            return Err(bad());
        }
        digest.update(t.encode());
        digest.update((r.payload.len() as u64).to_le_bytes());
        digest.update(&r.payload);
        eyes.push(json!({
            "stream":r.kind as u8,"sequence":r.sequence,"fourcc":r.fourcc,
            "width":r.width,"height":r.height,"host_receipt_us":t.host_receipt_us,
            "transport_timestamp_us":r.timestamp_us,"uvc_pts":t.uvc_pts
        }));
    }
    let pose_us = times[0].host_receipt_us.max(times[1].host_receipt_us);
    let mut temp = json!({"property":CURRENT,"status":"missing","max_age_us":MAX_AGE_US});
    if let Some(s) = sample {
        if !supported(firmware)
            || s.requested < 0
            || s.requested > s.observed
            || times.iter().any(|t| t.host_receipt_us < s.observed)
        {
            return Err(bad());
        }
        let values = temperatures(&s.raw).map_err(io::Error::other)?;
        let age = pose_us - s.requested;
        temp["status"] = if age <= MAX_AGE_US { "valid" } else { "stale" }.into();
        temp["requested_us"] = s.requested.into();
        temp["observed_us"] = s.observed.into();
        temp["age_us"] = (pose_us - s.observed).into();
        temp["age_upper_bound_us"] = age.into();
        temp["channels_milli_c"] = json!(values.map(|v| (v * 1000.).round() as i32));
        digest.update(&s.raw);
    }
    let mut descriptor = json!({
        "clock":"CLOCK_MONOTONIC", "pair_host_receipt_us":pose_us, "eyes":eyes,
        "temperature":temp, "firmware":firmware,"profile":profile,"driver_precision":precision,
        "transport":if direct {"direct-pts"} else {"v4l2"},
        "transport_stream_for_cal_camera":roles,"flip_x":mapping.flip_x,
        "settings":{"mode":"BlueLaser7Line","tracking":"Marker",
            "requested":{"exposure_us":exposure,"gain":gain,"laser_power":power,"white_led":0,"laser_enabled":true,"rgb":false,"imu":false},
            "actual":{"exposure_us":null,"gain":null,"laser_power":null,"source":"not_read_back"}},
        "basis":{"format":"ACTCAL01","absolute":true,"thermal_compensation":false,"sha256":format!("{:x}",Sha256::digest(&active))}
    });
    digest.update(serde_json::to_vec(&json!([
        meta["slot"],
        session["scanner"],
        session["driver"],
        session["board"],
        session["extra_direction"],
        descriptor
    ]))?);
    descriptor["evidence_sha256"] = format!("{:x}", digest.finalize()).into();
    Ok(descriptor)
}
