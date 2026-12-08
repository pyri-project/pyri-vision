"""Options for the variable selection lists of the vision dialogs (b-form-select)"""

import json


async def variable_options(db, tag: str):
    """The globals with tag. The ones tagged display:quiet (such as the images of a captured sequence) come last, in
    a "Quiet" group, so that they are reachable without crowding the list"""
    infos = await db.async_query_variables_info(json.dumps({"device": "globals", "tags": tag}), None)
    shown = []
    quiet = []
    for info in infos:
        tags = list(info.tags)
        if "display:quiet" in tags:
            bundles = [t.split(":", 1)[1].split("=", 1)[0] for t in tags if t.startswith("image_sequence:")]
            text = f"{info.name} ({', '.join(bundles)})" if bundles else info.name
            quiet.append({"value": info.name, "text": text})
        else:
            shown.append({"value": info.name, "text": info.name})
    if quiet:
        shown.append({"label": "Quiet (show quiet)", "options": quiet})
    return shown


def first_value(options):
    for o in options:
        if "value" in o:
            return o["value"]
        for o2 in o.get("options", []):
            return o2["value"]
    return None


async def image_sequence_options(db):
    """The captured image sequences: the bundles marked image_sequence"""
    counts = await db.async_query_tag_values(json.dumps({"device": "globals"}), "image_sequence", None)
    names = sorted(counts.keys()) if hasattr(counts, "keys") else sorted(dict(counts))
    return [{"value": n, "text": n} for n in names]
