"""Read the CAD build's manifests (prints/checks/<target>.json, written by `./cad/run build`) into Part rows.

Each manifest lists the parts one build target made: code, title, folder (under prints/), material, qty, size on the
bed, solid mass, checks and how to print it. Sync fills in what the CAD knows (name, folder, material, size, mass,
print notes; qty only for a new part) and never touches status or counts.
"""

import json

from django.conf import settings

from .models import Part


def manifest_parts() -> list[dict]:
  """Every part of every build target's manifest, in target order."""
  rows = []
  for m in sorted((settings.PRINTS / "checks").glob("*.json")):
    rows += json.loads(m.read_text()).get("parts", [])
  return rows


def sync() -> dict:
  """Create/refresh parts from every target's manifest. Returns counts."""
  created = updated = 0
  materials = dict(Part._meta.get_field("material").choices)
  for r in manifest_parts():
    part, new = Part.objects.get_or_create(code=r["code"], defaults={"stage": r["folder"], "name": r["title"]})
    part.name, part.stage = r["title"], r["folder"]
    part.material = r["material"] if r["material"] in materials else "other"
    part.size_mm, part.mass_g, part.print_notes = r["size_mm"], r["mass_g"], r.get("notes", "")
    if new:
      part.qty = r["qty"]
    part.save()
    created += new
    updated += not new
  return {"created": created, "updated": updated}
