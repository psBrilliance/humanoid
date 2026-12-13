import json

from django import template

register = template.Library()


@register.filter
def get(d, key):
  """{{ dict|get:key }}"""
  if isinstance(d, dict):
    return d.get(key, d.get(str(key)))
  return None


@register.filter
def pretty(obj):
  return json.dumps(obj, indent=2, sort_keys=True)


@register.filter
def secs(x):
  if x is None:
    return "-"
  return f"{x:.0f} s" if x < 120 else f"{x / 60:.1f} min"
