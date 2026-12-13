"""2026-12-12, going public: the schedule's "who" value for the person building it is "builder" (it was his name)."""

from django.db import migrations


def forwards(apps, schema_editor):
  apps.get_model("roadmap", "Task").objects.exclude(who__in=["builder", "claude", "bench", "order"]).update(who="builder")


def backwards(apps, schema_editor):
  pass


class Migration(migrations.Migration):
  dependencies = [("roadmap", "0002_schedule")]
  operations = [migrations.RunPython(forwards, backwards)]
