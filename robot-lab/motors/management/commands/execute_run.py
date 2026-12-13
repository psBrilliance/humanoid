"""Worker: run one queued bench command (started detached by motors.runner.launch)."""

from django.core.management.base import BaseCommand
from django.utils import timezone

from motors import runner
from motors.models import Run


class Command(BaseCommand):
  help = "Execute a queued Run on the Pi (internal; started by the web app)."

  def add_arguments(self, parser):
    parser.add_argument("run_id", type=int)

  def handle(self, *args, run_id, **opts):
    run = Run.objects.get(pk=run_id)
    if run.status != "queued":
      self.stderr.write(f"run {run_id} is {run.status}, not queued")
      return
    try:
      runner.execute(run)
    except Exception as e:  # never leave a run stuck in 'running'
      Run.objects.filter(pk=run_id).update(status="failed", finished=timezone.now(), note=f"worker error: {e!r}")
      raise
