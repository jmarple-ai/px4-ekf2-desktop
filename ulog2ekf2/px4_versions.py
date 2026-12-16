"""ULog input contracts. All inputs still run through the same v1.17.0 EKF."""
import json
from dataclasses import dataclass
from pathlib import Path


HERE = Path(__file__).resolve().parent
RELEASES = json.loads((HERE / "px4_releases.json").read_text(encoding="utf-8"))
COMMITS = {commit: tag for tag, commit in RELEASES.items()}
CHANGES = json.loads((HERE / "px4_replay_fields.json").read_text(encoding="utf-8"))
TOPICS = {topic for changes in CHANGES.values() for topic in changes}


@dataclass(frozen=True)
class Preset:
    tag: str
    minor: int
    fields: dict


def preset_for(tag):
    if tag not in RELEASES:
        raise RuntimeError(f"Unsupported PX4 release {tag!r}. See px4_releases.json for supported tags.")
    minor = int(tag.split(".")[1])
    fields = {}
    for revision in range(9, minor + 1):
        for topic, declaration in CHANGES[f"1.{revision}"].items():
            if declaration is None:
                del fields[topic]
            else:
                fields[topic] = {name: wire for wire, name in
                                 (entry.split() for entry in declaration.split(";"))}
    return Preset(tag, minor, fields)


def select_preset(word, commit, requested, ordinary, notes):
    """Prefer a full release hash. Do not guess a neighbouring patch or minor."""
    if requested:
        notes.append(f"Explicit input schema {requested}. Topic layouts will still be checked.")
        return preset_for(requested)
    word = int(word) if isinstance(word, int) and 0 < word <= 0xffffffff else 0
    declared = f"v{word >> 24}.{word >> 16 & 255}.{word >> 8 & 255}"
    stable = (word & 255) == 255
    commit = commit.strip().lower()
    pinned = COMMITS.get(commit)
    if pinned:
        if not word or (pinned == declared and (stable or ordinary)):
            if word and not stable:
                notes.append(f"Non-release build with the exact {pinned} commit.")
            return preset_for(pinned)
        reason = f"Release word 0x{word:08x} conflicts with the {pinned} commit."
    elif stable and declared in RELEASES and "dirty" not in commit:
        notes.append(f"Using declared {declared}. The commit is not verified against the release tag.")
        return preset_for(declared)
    else:
        reason = f"No supported release identified (release word 0x{word:08x})."
    raise RuntimeError(f"{reason} For a known compatible build, specify --release TAG explicitly.")


def translated_parameters(initial, minor, notes):
    """Map pre-1.14 controls, without overriding explicit modern values."""
    if minor > 13 or not initial.keys() & {"EKF2_AID_MASK", "EKF2_HGT_MODE", "EKF2_RNG_AID"}:
        return initial
    p = initial.copy()
    notes.append("Mapped legacy aiding, bias and height controls to v1.17.0 equivalents.")
    ev, gps = 0, 7
    if "EKF2_AID_MASK" in p:
        mask = int(p["EKF2_AID_MASK"])
        ev = int(bool(mask & 8)) | (4 if minor >= 10 and mask & 256 else 0) | (8 if mask & 16 else 0)
        gps = (gps & 2) | (5 if mask & 1 else 0) | (8 if mask & 128 else 0)
        p.setdefault("EKF2_OF_CTRL", int(bool(mask & 2)))
        p.setdefault("EKF2_DRAG_CTRL", int(bool(mask & 32)))
        p.setdefault("EKF2_IMU_CTRL", 1 if mask & 4 else 3)
        if mask & 64:
            notes.append("Using the recorded vision frame for the legacy vision rotation bit.")
    if "EKF2_HGT_MODE" in p:
        height = int(p["EKF2_HGT_MODE"])
        ev = (ev & ~2) | (2 if height == 3 else 0)
        gps = (gps & ~2) | (2 if height == 1 else 0)
        p.setdefault("EKF2_HGT_REF", height)
        if height == 2:
            p.setdefault("EKF2_RNG_CTRL", 2)
    if "EKF2_RNG_AID" in p:
        p.setdefault("EKF2_RNG_CTRL", int(bool(p["EKF2_RNG_AID"])))
    if "EKF2_AID_MASK" in p or "EKF2_HGT_MODE" in p:
        p.setdefault("EKF2_EV_CTRL", ev)
        p.setdefault("EKF2_GPS_CTRL", gps)
    return p
