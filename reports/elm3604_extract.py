"""Project full-rate ELM3604 bags onto the signals used by the dropout analysis."""

import argparse
import json
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml


SEND_FIX_NS = int(datetime.fromisoformat("2026-12-08T21:54:06+00:00").timestamp()) * 10**9
ELM_GRID_FIX_NS = int(datetime.fromisoformat("2026-12-08T23:19:17+00:00").timestamp()) * 10**9
TOPIC = "/riser/ethercat_cycle"
FIELDS = {
    "cycle": (
        "sequence", "read_entry_monotonic_ns", "interval_ns", "read_ns",
        "update_ns", "write_error_mask",
    ),
    "ethercat": (
        "application_time_from_read_ns", "reference_target_from_read_ns",
        "send_call_from_read_ns", "receive_send_sequence", "staged_send_sequence",
        "elm_wkc", "elm_wc_state", "elm_operational", "motor_wc_state",
        "read_error_mask", "shutdown_requested", "dc_profile_result",
    ),
    "elm": (
        "channel_1_status", "channel_2_status", "channel_3_status",
        "channel_1_counter_delta", "channel_2_counter_delta", "channel_3_counter_delta",
        "channel_1_6005_ns_lo", "channel_1_6005_ns_hi",
    ),
    "ethercat_slave_4": (
        "dc_0910_ns_lo", "dc_0910_ns_hi", "dc_0910_wkc", "dc_0910_frame",
    ),
    "left_force_plate": ("valid", "force.y", "force.z", "torque.x"),
    "ankle_wrench": (
        "valid", "updated", "tare_or_mass_active", "csv_playing", "multisine_enabled",
    ),
    "bottom_motor": ("velocity", "feedback_valid"),
    "controller_update_ns": ("inverted_pendulum",),
    "digital_inputs": ("button_4",),
}


def extract(bag, expected_rows, period_ns, destination):
    from control_msgs.msg import DynamicJointState
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("", ""))
    column_names = [f"{group}/{field}" for group, fields in FIELDS.items() for field in fields]
    columns = np.full((expected_rows, len(column_names)), np.nan)
    stamps = np.empty(expected_rows, dtype=np.int64)
    rows = 0
    selections = []
    while reader.has_next():
        topic, raw, recorded_ns = reader.read_next()
        if topic != TOPIC:
            continue
        message = deserialize_message(raw, DynamicJointState)
        if not rows:
            groups = {name: i for i, name in enumerate(message.joint_names)}
            if "left_force_plate" not in groups:
                print(f"{bag.name}: ELM fields absent", flush=True)
                return False
            start = 0
            for group, fields in FIELDS.items():
                if group in groups:
                    group_index = groups[group]
                    names = message.interface_values[group_index].interface_names
                    wanted = [(start + i, names.index(field)) for i, field in enumerate(fields) if field in names]
                    if wanted:
                        destination_indices, source_indices = zip(*wanted)
                        selections.append((group_index, list(destination_indices), list(source_indices)))
                start += len(fields)
        header = message.header.stamp
        stamp_ns = header.sec * 10**9 + header.nanosec
        if stamp_ns != recorded_ns:
            raise ValueError(f"{bag.name}: source and storage stamps disagree on row {rows + 1}")
        stamps[rows] = stamp_ns
        for group_index, destination_indices, source_indices in selections:
            values = message.interface_values[group_index].values
            columns[rows, destination_indices] = [values[index] for index in source_indices]
        rows += 1

    if rows != expected_rows:
        raise ValueError(f"{bag.name}: metadata expects {expected_rows} rows, read {rows}")
    summary_path = bag / "cycle_summary.json"
    summary = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
    fields = dict(zip(column_names, columns.T))
    np.savez(destination, stamped_ns=stamps, period_ns=period_ns,
             source_bytes=sum(p.stat().st_size for p in bag.glob("*.mcap")),
             recorder_captured=summary.get("captured_cycles", -1),
             recorder_attempted=summary.get("attempted_cycles", -1),
             recorder_dropped=summary.get("queue_dropped", -1), **fields)
    print(f"{bag.name}: {rows:,} rows", flush=True)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path, help="directory containing the local bag directories")
    parser.add_argument("projection", type=Path, help="scratch directory for reduced full-cycle arrays")
    args = parser.parse_args()
    args.projection.mkdir(parents=True, exist_ok=True)
    for metadata in sorted(args.data.glob("ethercat_*/metadata.yaml")):
        bag = metadata.parent
        info = yaml.safe_load(metadata.read_text())["rosbag2_bagfile_information"]
        start_ns = info["starting_time"]["nanoseconds_since_epoch"]
        if start_ns + info["duration"]["nanoseconds"] < SEND_FIX_NS:
            continue
        counts = {item["topic_metadata"]["name"]: item["message_count"]
                  for item in info["topics_with_message_count"]}
        if TOPIC in counts and counts[TOPIC]:
            period_ns = int(info["custom_data"]["riser_cycle_ns"])
            if period_ns != 1_000_000:
                raise ValueError(f"{bag.name}: expected 1 kHz, got period {period_ns} ns")
            extract(bag, counts[TOPIC], period_ns, args.projection / f"{bag.name}.npz")


if __name__ == "__main__":
    main()
