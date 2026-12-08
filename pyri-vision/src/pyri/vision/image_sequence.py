"""Captured image sequences (PLAN_0.5.md, section 3).

A sequence is a bundle: every member has bundle:<seq>=<index> and image_sequence:<seq>. Each image is tagged
kind:image. With the system state, each image and its state (kind:system_state) are also in a pair bundle,
<seq>_capture_01, ..., tagged image_capture:<pair>, which is how a calibration finds the state of an image.
"""

import json
from typing import List, NamedTuple, Optional

import RobotRaconteur as RR


class SequenceImage(NamedTuple):
    name: str
    # The variable with the system state captured with the image, or None
    state_name: Optional[str]


def sequence_names(var_storage) -> List[str]:
    """The names of the captured image sequences (the bundles marked image_sequence)"""
    return sorted(var_storage.query_tag_values(json.dumps({"device": "globals"}), "image_sequence").keys())


def sequence_images(var_storage, sequence: str) -> List[SequenceImage]:
    """The images of a sequence in key order, with their system states. Raises InvalidArgumentException if the
    sequence does not exist or has no images"""
    members = var_storage.getf_bundle_variables("globals", sequence)
    if len(members) == 0:
        raise RR.InvalidArgumentException(f"The image sequence {sequence!r} does not exist")
    infos = {
        i.name: list(i.tags)
        for i in var_storage.query_variables_info(
            json.dumps({"device": "globals", "tags": {"$all": [f"bundle:{sequence}", "kind:image"]}})
        )
    }
    res = []
    for m in members:
        tags = infos.get(m.name)
        if tags is None:
            continue
        state_name = None
        for t in tags:
            if t.startswith("image_capture:"):
                pair = t.split(":", 1)[1]
                states = var_storage.query_variables(
                    json.dumps({"device": "globals", "tags": {"$all": [f"image_capture:{pair}", "kind:system_state"]}})
                )
                if len(states) > 0:
                    state_name = states[0].name
                break
        res.append(SequenceImage(m.name, state_name))
    if len(res) == 0:
        raise RR.InvalidArgumentException(f"The image sequence {sequence!r} has no images")
    return res
