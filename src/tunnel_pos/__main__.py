"""CLI entry point: `python -m tunnel_pos {export,parity,validate}`."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .export import (
    export_all_scenarios,
    export_live_drives,
    export_live_single_scenario,
    export_single_scenario,
    validate_data_dir,
    verify_kaggle_parity,
)
from .io_sync import load_config


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="tunnel_pos", description="PointR Through the Tunnel positioning CLI")
    sub = parser.add_subparsers(dest="command", required=True)

    p_exp = sub.add_parser("export", help="Export 50 Hz .js live runtime drives (v2.0) or offline bundles (v1.0)")
    p_exp.add_argument("--config", default="configs/default_config.json", help="Path to config JSON")
    p_exp.add_argument("--out", default=None, help="Output directory (overrides config export.out_dir)")
    p_exp.add_argument("--drive", default=None, help="Single drive/route ID for live scenario export")
    p_exp.add_argument("--t0", type=float, default=None, help="Tunnel entry timestamp (s) for live export")
    p_exp.add_argument("--duration", type=int, default=None, help="Outage duration (s) for live export")
    p_exp.add_argument("--set", action="append", default=[], dest="overrides", help="Config override key=val")
    p_exp.add_argument(
        "--offline-bundles",
        action="store_true",
        help="Export legacy v1.0 precomputed scenario bundles (scenarios/*.js) instead of v2.0 live drives",
    )

    p_par = sub.add_parser("parity", help="Run P1-P7 parity checks against Kaggle reference CSVs")
    p_par.add_argument("--config", default="configs/default_config.json", help="Path to config JSON")
    p_par.add_argument("--kaggle", default="kaggle", help="Path to read-only kaggle/ folder")

    p_val = sub.add_parser("validate", help="Validate exported simulator/data directory")
    p_val.add_argument("data_dir", nargs="?", default="simulator/data", help="Directory containing index.js")

    args = parser.parse_args(argv)

    if args.command == "export":
        cfg = load_config(args.config, overrides=args.overrides)
        out_dir = Path(args.out) if args.out else Path(cfg["export"]["out_dir"])
        live_args = [args.drive is not None, args.t0 is not None, args.duration is not None]
        if any(live_args):
            if not all(live_args):
                parser.error("--drive, --t0, and --duration must all be provided together")
            if args.offline_bundles:
                bundle = export_single_scenario(cfg, args.drive, args.t0, args.duration, out_dir=out_dir)
                sc = bundle["scenario"]
                print(
                    f"Exported v1.0 offline scenario {sc['id']} -> {out_dir / 'scenarios' / (sc['id'] + '.js')} "
                    f"(EKF 2D RMSE={bundle['metrics']['ekf2d']['pos_2d_rmse_m']:.2f} m, "
                    f"1D KF 2D RMSE={bundle['metrics']['kf1d']['pos_2d_rmse_m']:.2f} m)"
                )
            else:
                entry = export_live_single_scenario(cfg, args.drive, args.t0, args.duration, out_dir=out_dir)
                ds = entry["default_summary"]
                print(
                    f"Exported live scenario {entry['id']} -> {out_dir / 'drives' / (entry['route_id'] + '.js')} "
                    f"(EKF 2D RMSE={ds['ekf2d_pos_rmse_m']:.2f} m, "
                    f"1D KF 2D RMSE={ds['kf1d_pos_rmse_m']:.2f} m)"
                )
        elif args.offline_bundles:
            index_obj = export_all_scenarios(cfg, out_dir=out_dir)
            print(
                f"Exported {len(index_obj['scenarios'])} v1.0 offline scenarios across "
                f"{len(index_obj['routes'])} routes -> {out_dir}"
            )
        else:
            index_obj = export_live_drives(cfg, out_dir=out_dir)
            print(
                f"Exported {len(index_obj['scenarios'])} scenarios across "
                f"{len(index_obj['routes'])} live drives -> {out_dir}"
            )
        return 0

    if args.command == "parity":
        cfg = load_config(args.config)
        summary = verify_kaggle_parity(cfg, kaggle_dir=Path(args.kaggle))
        for k, v in summary.items():
            print(f"  {k}: {v}")
        print("All P1-P7 parity checks PASSED.")
        return 0

    if args.command == "validate":
        ids = validate_data_dir(Path(args.data_dir))
        print(f"Validated {len(ids)} scenarios in {args.data_dir}: ALL OK.")
        return 0

    return 1


if __name__ == "__main__":
    sys.exit(main())
