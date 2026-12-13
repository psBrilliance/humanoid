from django.conf import settings

from . import runner


def lab(request):
  """Every page shows the bench state (the run holding it, the Pi's status) and the link to the Claude chat."""
  return {"active_run": runner.busy(), "pi": runner.pi_status_cached(), "chat_url": settings.CHAT_URL}
