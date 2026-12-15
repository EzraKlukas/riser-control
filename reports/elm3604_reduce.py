"""Build portable ELM3604 event tables from elm3604_extract.py projections."""

import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import yaml

from elm3604_extract import ELM_GRID_FIX_NS, SEND_FIX_NS


STAMP_TOLERANCE_NS = 50_000
CONTEXT_ROWS = 12
DEADLINE_NS = 500_000
MOTION_THRESHOLD_M_S = 0.001
BENCH_CALIBRATION = (Path(__file__).resolve().parents[1] / "src/riser_bringup/config"
                     / "force_plate_wrench_calibration.yaml")


def words(lo, hi):
    """PDO words are exact doubles in the bag. Recombine as integers."""
    present = np.isfinite(lo) & np.isfinite(hi)
    stamp = np.zeros(len(lo), dtype=np.int64)
    stamp[present] = (hi[present].astype(np.int64) << 32) | lo[present].astype(np.int64)
    return stamp, present


def previous(values):
    return np.r_[np.nan, values[:-1]]


def grid_steps(advance_ns, period_ns):
    steps = np.zeros(len(advance_ns), dtype=np.int64)
    forward = np.isfinite(advance_ns) & (advance_ns > 0)
    steps[forward] = np.rint(advance_ns[forward] / period_ns).astype(np.int64)
    return np.where((steps > 0) & (abs(advance_ns - steps * period_ns) <= STAMP_TOLERANCE_NS),
                    steps, 0)


def estimated_volts(d, calibration):
    # Live ELM channels X1/X2/X3 feed Mx/Fz/Fy in that order.
    plate = calibration["plates"]["left"]
    bridge = calibration["bridge_calibration"]
    matrix = np.array(bridge["inverse_sensitivity_si_by_serial"][plate["serial_number"]])
    rows = [3, 2, 1]
    active_matrix = matrix[np.ix_(rows, rows)]
    wrench = np.stack([d[f"left_force_plate/{name}"] for name in ("torque.x", "force.z", "force.y")])
    bridge_uv_v = np.linalg.solve(active_matrix, wrench)
    volts_per_uv_v = np.array(bridge["msa6_gain"]) * bridge["msa6_excitation_v"] / 1e6
    return bridge_uv_v * volts_per_uv_v[:, None]


def analyze(path, calibration, bag_root):
    with np.load(path) as projection:
        d = dict(projection)

    stamps = d["stamped_ns"]
    n = len(stamps)
    period = int(d["period_ns"])
    seq_raw = d["cycle/sequence"]
    if not np.isfinite(seq_raw).all() or np.any(np.diff(seq_raw) <= 0):
        raise ValueError(f"{path.stem}: invalid cycle sequence")
    seq = seq_raw.astype(np.int64)
    scope = stamps >= SEND_FIX_NS
    adjacent = np.r_[False, np.diff(seq) == 1]
    capture_holes = np.r_[seq[0] - 1, np.diff(seq) - 1]
    attempted = int(d["recorder_attempted"])
    captured = int(d["recorder_captured"])
    dropped = int(d["recorder_dropped"])
    tail_holes = max(0, attempted - seq[-1])
    if captured >= 0 and not (captured == n and attempted == n + dropped
                              and capture_holes.sum() + tail_holes == dropped):
        raise ValueError(f"{path.stem}: incomplete projection or inconsistent recorder summary")

    status = np.stack([d[f"elm/channel_{i}_status"] for i in (1, 2, 3)], axis=1)
    counters = np.stack([d[f"elm/channel_{i}_counter_delta"] for i in (1, 2, 3)], axis=1)
    have_status = np.isfinite(status)
    header = np.where(have_status, status, 0).astype(np.uint16)
    declared_valid = d["left_force_plate/valid"]
    if not np.isin(declared_valid, [0, 1]).all():
        raise ValueError(f"{path.stem}: missing or unknown force plate validity")
    invalid = declared_valid == 0
    wc_state = d["ethercat/elm_wc_state"]
    operational = d["ethercat/elm_operational"]
    bus_unavailable = (wc_state != 2) | (operational != 1)
    header_bad = np.any(have_status & (((header & 0xFF) != 1) | ((header & 0x2700) != 0)), axis=1)
    counter_repeat = np.any(counters == 0, axis=1)
    counter_jump = np.any(counters > 1, axis=1)
    missing_history = np.any(~np.isfinite(counters), axis=1) & ~bus_unavailable
    expected_invalid = bus_unavailable | header_bad | counter_repeat | missing_history
    if not np.array_equal(invalid, expected_invalid):
        raise ValueError(f"{path.stem}: captured validity disagrees with Elm3604::read()")

    sample_ns, have_stamp = words(d["elm/channel_1_6005_ns_lo"], d["elm/channel_1_6005_ns_hi"])
    zero_stamp = have_stamp & (sample_ns == 0)
    positive_stamp = have_stamp & ~zero_stamp
    stamp_pair = adjacent & positive_stamp & np.r_[False, positive_stamp[:-1]]
    # Subtract before exposing NaNs to keep timestamp arithmetic exact.
    advance_ns = np.where(stamp_pair, np.r_[0, np.diff(sample_ns)], np.nan)
    steps = grid_steps(advance_ns, period)
    missed = np.maximum(steps - 1, 0)
    repeat = advance_ns == 0
    off_grid_stamp = stamp_pair & ~repeat & (steps == 0)

    tick = d["cycle/read_entry_monotonic_ns"] + d["ethercat/application_time_from_read_ns"]
    tick_advance = tick - previous(tick)
    skipped_ticks = np.where(adjacent, np.maximum(grid_steps(tick_advance, period) - 1, 0), 0)
    tick_repeat = adjacent & (tick_advance == 0)
    phase_ns = d["ethercat/send_call_from_read_ns"] - d["ethercat/application_time_from_read_ns"]
    reference_phase_ns = (d["ethercat/reference_target_from_read_ns"]
                          - d["ethercat/application_time_from_read_ns"])
    rx = d["ethercat/receive_send_sequence"]
    tx = d["ethercat/staged_send_sequence"]
    if not np.isfinite(tx).all() or np.any(np.diff(tx) <= 0):
        raise ValueError(f"{path.stem}: invalid staged send sequence")
    tx_row = np.minimum(np.searchsorted(tx, rx), n - 1)
    match = (tx[tx_row] == rx) & (tx_row < np.arange(n))
    read_errors = d["ethercat/read_error_mask"].astype(np.int64)
    write_errors = d["cycle/write_error_mask"].astype(np.int64)
    rx_errors = np.where(match, write_errors[tx_row], np.nan)
    rx_phase_ns = np.where(match, phase_ns[tx_row], np.nan)
    rx_late = match & ((write_errors[tx_row] & 32) != 0)
    rx_early = match & (rx_phase_ns < DEADLINE_NS)
    rx_write_work_ns = np.where(match, d["cycle/update_ns"][tx_row] + d["cycle/read_ns"][tx_row], np.nan)

    dc_ns, have_dc = words(d["ethercat_slave_4/dc_0910_ns_lo"], d["ethercat_slave_4/dc_0910_ns_hi"])
    dc_frame = d["ethercat_slave_4/dc_0910_frame"]
    age_measured = have_dc & (d["ethercat_slave_4/dc_0910_wkc"] == 1) & positive_stamp
    age_ns = np.where(age_measured, dc_ns - sample_ns, np.nan)

    wrench_updated = d["ankle_wrench/updated"] == 1
    tare = np.where(wrench_updated, d["ankle_wrench/tare_or_mass_active"], np.nan)
    tare_adjacent = ((tare == 1) | (adjacent & (previous(tare) == 1))
                     | (np.r_[adjacent[1:], False] & (np.r_[tare[1:], np.nan] == 1)))
    csv = np.where(wrench_updated, d["ankle_wrench/csv_playing"], np.nan)
    multisine = np.where(wrench_updated, d["ankle_wrench/multisine_enabled"], np.nan)
    valid_wrench = np.where(wrench_updated, d["ankle_wrench/valid"], np.nan)

    event = (invalid | repeat | counter_jump | (missed > 0) | off_grid_stamp | zero_stamp
             | (capture_holes > 0))
    primary = np.select(
        [bus_unavailable & invalid, zero_stamp & invalid, header_bad & invalid,
         (counter_repeat | repeat) & invalid,
         invalid, missed > 0, repeat, counter_jump, off_grid_stamp, zero_stamp, capture_holes > 0],
        ["Bus unavailable", "No sample / zero clock", "Terminal header", "Stale PDO", "Counter history",
         "Timestamp gap", "Repeated timestamp", "Counter jump", "Off-grid timestamp",
         "Zero timestamp", "Recorder sequence gap"], default="",
    )
    event &= scope
    # An episode joins continuous evidence rows. A healthy row or a recorder hole breaks it.
    starts = event & (~np.r_[False, event[:-1]] | ~adjacent)
    episode = np.where(event, np.cumsum(starts), 0)
    short_name = path.stem.removeprefix("ethercat_")
    in_scope = np.flatnonzero(scope)
    when = pd.to_datetime(stamps[in_scope[[0, -1]]], unit="ns", utc=True)
    with (bag_root / path.stem / "metadata.yaml").open() as source:
        settings = yaml.safe_load(source)["rosbag2_bagfile_information"]["custom_data"]

    button_4 = d["digital_inputs/button_4"]
    velocity = np.where(d["bottom_motor/feedback_valid"] == 1, d["bottom_motor/velocity"], np.nan)
    pendulum_update_ns = d["controller_update_ns/inverted_pendulum"]
    topics = {
        "all": scope,
        "RX send late": scope & rx_late,
        "RX send on time": scope & match & ~rx_late,
        "RX send unavailable": scope & ~match,
        "RX send before 500 us": scope & rx_early,
        "host tick skipped": scope & (skipped_ticks > 0),
        "host tick repeated": scope & tick_repeat,
        "software tare/mass active": scope & (tare == 1),
        "software tare/mass active ±1 row": scope & tare_adjacent,
        "software tare/mass inactive and updated": scope & (tare == 0) & ~tare_adjacent,
        "software wrench update absent": scope & ~wrench_updated,
        "CSV perturbation playing": scope & (csv == 1),
        "multisine enabled": scope & (multisine == 1),
        "button 4 held": scope & (button_4 == 1),
        "bottom carriage moving (over 1 mm/s)": scope & (abs(velocity) > MOTION_THRESHOLD_M_S),
        "inverted pendulum update timed": scope & (pendulum_update_ns > 0),
    }
    for phase_lo, phase_hi in ((0, 495), (495, 500), (500, 505), (505, 550), (550, np.inf)):
        topics[f"RX phase [{phase_lo}, {phase_hi}) us"] = scope & (rx_phase_ns >= phase_lo * 1e3) & (rx_phase_ns < phase_hi * 1e3)
    conditions = []
    for name, condition in topics.items():
        conditions.append({
            "run": short_name, "condition": name, "cycles": int(condition.sum()),
            "invalid": int((condition & invalid).sum()), "events": int((condition & event).sum()),
            "timestamp_repeats": int((condition & repeat).sum()),
            "unseen_slots": int(missed[condition].sum()),
            "clock_resolved_slots": int(steps[condition].sum()),
        })

    run = {
        "run": short_name, "start_utc": when[0].isoformat(), "end_utc": when[1].isoformat(),
        "commissioning_disabled": int(settings["riser_commissioning_disabled"]),
        "grid_era": "After ELM alignment" if stamps[in_scope[0]] >= ELM_GRID_FIX_NS else "Before ELM alignment",
        "mcap_bytes": int(d["source_bytes"]), "cycles": int(scope.sum()), "invalid": int((scope & invalid).sum()),
        "events": int(event.sum()), "episodes": int(starts.sum()),
        "timestamp_repeats": int((scope & repeat).sum()), "timestamp_gap_rows": int((scope & (missed > 0)).sum()),
        "unseen_slots": int(missed[scope].sum()), "clock_resolved_slots": int(steps[scope].sum()),
        "off_grid_timestamp": int((scope & off_grid_stamp).sum()), "zero_timestamp": int((scope & zero_stamp).sum()),
        "bus_unavailable": int((scope & bus_unavailable).sum()), "header_bad": int((scope & header_bad).sum()),
        "counter_repeat": int((scope & counter_repeat).sum()), "counter_jump": int((scope & counter_jump).sum()),
        "capture_queue_drops": dropped, "sequence_holes": int(capture_holes.sum()) + tail_holes,
        "host_skipped_ticks": int(skipped_ticks[scope].sum()), "host_repeated_ticks": int((scope & tick_repeat).sum()),
        "late_sends": int(np.count_nonzero((write_errors[scope] & 32))),
        "read_errors": int(np.count_nonzero(read_errors[scope])),
        "nonlate_write_errors": int(np.count_nonzero((write_errors[scope] & 31))),
        "unmatched_rx": int((scope & ~match).sum()),
        "rx_dc_samples": int((scope & age_measured).sum()),
    }
    for key, array in (("send_phase_us", phase_ns / 1e3), ("elm_age_us", age_ns / 1e3)):
        good = array[scope & np.isfinite(array)]
        percentiles = np.percentile(good, [0, 50, 99, 100]) if good.size else [np.nan] * 4
        run.update({f"{key}_{label}": value for label, value in zip(("min", "median", "p99", "max"), percentiles)})

    e = np.flatnonzero(event)
    changes = np.zeros(n + 1, dtype=np.int64)
    np.add.at(changes, np.maximum(e - CONTEXT_ROWS, 0), 1)
    np.add.at(changes, np.minimum(e + CONTEXT_ROWS + 1, n), -1)
    near_event = np.cumsum(changes[:-1]) > 0
    keep = near_event | (scope & rx_late)
    volts = estimated_volts(d, calibration)[:, keep]
    volts[:, bus_unavailable[keep]] = np.nan
    table = {
        "run": short_name, "cycle": seq[keep], "utc_ns": stamps[keep],
        "t_s": (stamps[keep] - stamps[in_scope[0]]) / 1e9,
        "episode": episode[keep], "primary": primary[keep], "invalid": invalid[keep],
        "unseen_slots": missed[keep], "recorder_holes_before": capture_holes[keep],
        "skipped_host_ticks": skipped_ticks[keep], "host_tick_repeat": tick_repeat[keep],
        "elm_6005_ns": pd.array([int(x) if present else None
                                for x, present in zip(sample_ns[keep], have_stamp[keep])], dtype="Int64"),
        "elm_step_us": advance_ns[keep] / 1e3, "elm_age_us": age_ns[keep] / 1e3,
        "dc_frame": dc_frame[keep], "elm_wkc": d["ethercat/elm_wkc"][keep],
        "elm_wc_state": wc_state[keep], "elm_operational": operational[keep],
        "motor_wc_state": d["ethercat/motor_wc_state"][keep],
        "read_interval_us": d["cycle/interval_ns"][keep] / 1e3, "read_error_mask": read_errors[keep],
        "rx_send_seq": rx[keep], "rx_send_phase_us": rx_phase_ns[keep] / 1e3,
        "rx_read_and_update_us": rx_write_work_ns[keep] / 1e3, "rx_write_error_mask": rx_errors[keep],
        "tx_send_phase_us": phase_ns[keep] / 1e3, "tx_reference_phase_us": reference_phase_ns[keep] / 1e3,
        "tx_write_error_mask": write_errors[keep], "shutdown_requested": d["ethercat/shutdown_requested"][keep],
        "wrench_valid": valid_wrench[keep], "tare_or_mass": tare[keep], "tare_or_mass_near": tare_adjacent[keep],
        "csv_playing": csv[keep], "multisine": multisine[keep], "button_4": button_4[keep],
        "bottom_velocity_m_s": velocity[keep], "pendulum_update_us": pendulum_update_ns[keep] / 1e3,
    }
    for i in range(3):
        table[f"ch{i+1}_status"] = pd.array(status[keep, i], dtype="UInt16")
        table[f"ch{i+1}_delta"] = pd.array(counters[keep, i], dtype="UInt8")
        table[f"ch{i+1}_volts_est"] = np.round(volts[i], 5)
    details = pd.DataFrame(table)
    events = details.loc[details.episode > 0]
    context = details.loc[near_event[keep] & (details.episode == 0)]
    late_controls = details.loc[rx_late[keep]]
    episodes = []
    for number, group in events.groupby("episode", sort=True):
        first, last = group.iloc[0], group.iloc[-1]
        episodes.append({
            "run": short_name, "episode": number, "cycle_start": first.cycle, "cycle_end": last.cycle,
            "utc_start_ns": first.utc_ns, "t_start_s": first.t_s, "t_end_s": last.t_s,
            "rows": len(group), "invalid": int(group.invalid.sum()), "unseen_slots": int(group.unseen_slots.sum()),
            "evidence": " + ".join(sorted(group.primary.unique())),
            "near_software_tare_or_mass": bool(group.tare_or_mass_near.any()),
        })
    return run, conditions, events, context, episodes, late_controls


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("projection", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--bags", type=Path, default=Path("data"), help="directory for source bag metadata")
    args = parser.parse_args()
    calibration = yaml.safe_load(BENCH_CALIBRATION.read_text())
    paths = sorted(args.projection.glob("ethercat_*.npz"))
    if not paths:
        parser.error(f"no projections in {args.projection}")
    args.output.mkdir(parents=True, exist_ok=True)
    runs, conditions, events, context, episodes, late_controls = [], [], [], [], [], []
    for path in paths:
        run, exposure, rows, nearby, groups, late = analyze(path, calibration, args.bags)
        runs.append(run)
        conditions.extend(exposure)
        events.append(rows)
        context.append(nearby)
        episodes.extend(groups)
        late_controls.append(late)
        print(f"{run['run']}: {run['events']:,} event rows, {run['invalid']:,} invalid, "
              f"{run['unseen_slots']:,} unseen sample slots", flush=True)
    pd.DataFrame(runs).to_csv(args.output / "runs.csv", index=False, float_format="%.3f")
    pd.DataFrame(conditions).to_csv(args.output / "conditions.csv", index=False)
    episode_columns = ["run", "episode", "cycle_start", "cycle_end", "utc_start_ns",
                       "t_start_s", "t_end_s", "rows", "invalid", "unseen_slots",
                       "evidence", "near_software_tare_or_mass"]
    pd.DataFrame(episodes, columns=episode_columns).to_csv(args.output / "episodes.csv", index=False)
    for tables, name in ((events, "events"), (context, "context")):
        pd.concat(tables, ignore_index=True).to_csv(args.output / f"{name}.csv.gz", index=False, float_format="%.9g")
    pd.concat(late_controls, ignore_index=True).to_csv(args.output / "late_receives.csv",
                                                     index=False, float_format="%.9g")


if __name__ == "__main__":
    main()
