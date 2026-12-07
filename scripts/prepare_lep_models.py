#!/usr/bin/env python3

from __future__ import annotations

import argparse
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List

TARGET_SDF_VERSION = "1.9"

REQUIRED_MODELS: Dict[str, str] = {
    "lep_tower": "meshes/tower.dae",
    "lep_insulator_black": "meshes/lep_insulator_black.dae",
    "lep_insulator_brown": "meshes/lep_insulator_brown.dae",
    "lep_insulator_red": "meshes/lep_insulator_red.dae",
}


def upgrade_sdf_version_attr(path: Path) -> bool:
    text = path.read_text(encoding="utf-8")
    updated, count = re.subn(
        r'(<sdf\s+version\s*=\s*["\'])1\.[0-9]+(["\'])',
        rf"\g<1>{TARGET_SDF_VERSION}\g<2>",
        text,
    )
    if count == 0:
        raise RuntimeError(f"No <sdf version='1.x'> tag found in {path}")
    updated = updated.replace("\r\n", "\n")
    if not updated.endswith("\n"):
        updated += "\n"
    if updated != text:
        path.write_text(updated, encoding="utf-8", newline="\n")
        return True
    return False


def validate_model_xml(model_dir: Path, model_name: str, expected_mesh_rel: str) -> None:
    cfg_path = model_dir / "model.config"
    sdf_path = model_dir / "model.sdf"
    mesh_path = model_dir / expected_mesh_rel

    if not mesh_path.is_file():
        raise FileNotFoundError(f"Missing COLLADA mesh: {mesh_path}")

    cfg_root = ET.parse(cfg_path).getroot()
    sdf_tag = cfg_root.find("sdf")
    if sdf_tag is None or sdf_tag.attrib.get("version") != TARGET_SDF_VERSION:
        raise RuntimeError(f"{cfg_path}: expected <sdf version='{TARGET_SDF_VERSION}'>")

    sdf_root = ET.parse(sdf_path).getroot()
    if sdf_root.attrib.get("version") != TARGET_SDF_VERSION:
        raise RuntimeError(f"{sdf_path}: expected <sdf version='{TARGET_SDF_VERSION}'>")

    visuals = sdf_root.findall(".//visual")
    if not visuals:
        raise RuntimeError(f"{sdf_path}: no <visual> elements found")

    expected_uri = f"model://{model_name}/{expected_mesh_rel}"
    uris = [(u.text or "").strip() for u in sdf_root.findall(".//visual//mesh/uri")]
    if expected_uri not in uris:
        raise RuntimeError(f"{sdf_path}: expected mesh URI '{expected_uri}', got {uris}")

    # без <material> сохраняются цвета COLLADA
    for vis in visuals:
        if vis.find("material") is not None:
            raise RuntimeError(
                f"{sdf_path}: <visual> contains <material> override which breaks COLLADA colors in Gazebo Sim 8"
            )

    collisions = sdf_root.findall(".//collision")
    if not collisions:
        raise RuntimeError(f"{sdf_path}: expected at least one <collision> block")


def main() -> int:
    parser = argparse.ArgumentParser(description="Adapt LEP models to Gazebo Harmonic SDF 1.9.")
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
        help="Path to repository root.",
    )
    args = parser.parse_args()

    models_root = args.repo_root / "models"
    changed_files: List[str] = []

    for model_name, mesh_rel in REQUIRED_MODELS.items():
        model_dir = models_root / model_name
        if not model_dir.is_dir():
            raise FileNotFoundError(f"Model directory not found: {model_dir}")

        for fname in ("model.config", "model.sdf"):
            fpath = model_dir / fname
            if not fpath.is_file():
                raise FileNotFoundError(f"Missing file: {fpath}")
            if upgrade_sdf_version_attr(fpath):
                changed_files.append(str(fpath.relative_to(args.repo_root)))

        validate_model_xml(model_dir, model_name, mesh_rel)
        print(f"[prepare_lep_models] OK: {model_name} (SDF {TARGET_SDF_VERSION}, {mesh_rel})")

    if changed_files:
        print(f"[prepare_lep_models] Updated {len(changed_files)} file(s): {changed_files}")
    else:
        print("[prepare_lep_models] All model XML files already up to date (idempotent).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
