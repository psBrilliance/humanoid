from decimal import Decimal
from unittest import mock

from django.core.management import call_command
from django.test import TestCase
from django.urls import reverse

from .models import BomItem, Phase, Step


@mock.patch("motors.runner.pi_status_cached", new=lambda: {"reachable": True, "in_sync": True})
class RoadmapTests(TestCase):
  def setUp(self):
    call_command("seed_roadmap", stdout=open("/dev/null", "w"))

  def test_seed_is_idempotent_and_keeps_edits(self):
    s = Step.objects.first()
    s.status = "blocked"
    s.save()
    n = (Phase.objects.count(), Step.objects.count(), BomItem.objects.count())
    call_command("seed_roadmap", stdout=open("/dev/null", "w"))
    self.assertEqual(n, (Phase.objects.count(), Step.objects.count(), BomItem.objects.count()))
    s.refresh_from_db()
    self.assertEqual(s.status, "blocked")

  def test_jetson_is_on_the_bom_under_electronics(self):
    j = BomItem.objects.get(name__startswith="NVIDIA Jetson Orin Nano Super")
    self.assertEqual((j.phase.key, j.unit_cost, j.status), ("electronics", Decimal("399"), "to_buy"))

  def test_finishing_a_step_dates_it_and_starts_its_phase(self):
    leg = Phase.objects.get(key="leg")
    step = leg.steps.first()
    self.client.post(reverse("step_update", args=[step.pk]), {"status": "done"})
    step.refresh_from_db()
    leg.refresh_from_db()
    self.assertIsNotNone(step.done_on)
    self.assertEqual(leg.status, "doing")
    self.assertIsNotNone(leg.started)

  def test_bom_totals(self):
    page = self.client.get(reverse("bom"))
    spent = sum(i.total for i in BomItem.objects.filter(status__in=("have", "ordered")) if i.total is not None)
    self.assertEqual(page.context["spent"], spent)
    self.assertContains(page, "Jetson")

  def test_pages_render(self):
    for url in (reverse("plan"), reverse("bom"), reverse("bom_new"), reverse("bom_item", args=[BomItem.objects.first().pk]),
                reverse("dashboard")):
      self.assertEqual(self.client.get(url).status_code, 200, url)


@mock.patch("motors.runner.pi_status_cached", new=lambda: {"reachable": True, "in_sync": True})
class ScheduleTests(TestCase):
  """The Dec 20 schedule (2026-12-09): dated tasks, days left, overdue, the banner on the plan page."""

  def setUp(self):
    import datetime as dt
    from roadmap.models import Task
    self.dt, self.Task = dt, Task
    self.d0 = dt.date(2026, 12, 10)
    Task.objects.create(day=self.d0, title="Hip plate done", who="builder")
    Task.objects.create(day=self.d0 + dt.timedelta(days=1), title="Hip on leg D", who="builder", milestone=True)
    Task.objects.create(day=self.d0 + dt.timedelta(days=1), title="Hip stops", who="bench")

  def test_summary_counts_overdue_and_days_left(self):
    from roadmap.views import schedule_summary
    s = schedule_summary(today=self.d0 + self.dt.timedelta(days=1))
    self.assertEqual(s["days_left"], 9)
    self.assertEqual([t.title for t in s["overdue"]], ["Hip plate done"])
    self.assertFalse(s["on_track"])
    self.assertEqual([t.title for t in s["todays"]], ["Hip on leg D", "Hip stops"])
    self.assertEqual(s["next_milestone"].title, "Hip on leg D")
    self.Task.objects.filter(title="Hip plate done").update(status="done")
    self.assertTrue(schedule_summary(today=self.d0 + self.dt.timedelta(days=1))["on_track"])

  def test_pages_render_and_status_update(self):
    self.assertContains(self.client.get("/plan/schedule/"), "Hip on leg D")
    self.assertContains(self.client.get("/"), "Two legs walking on the gamepad")
    t = self.Task.objects.get(title="Hip stops")
    r = self.client.post(f"/plan/task/{t.pk}/", {"status": "done"})
    self.assertEqual(r.status_code, 302)
    t.refresh_from_db()
    self.assertEqual(t.status, "done")
    self.assertIsNotNone(t.done_on)
    self.client.post(f"/plan/task/{t.pk}/", {"status": "moved", "day": "2026-12-12"})
    t.refresh_from_db()
    self.assertEqual((t.status, t.day, t.done_on), ("moved", self.dt.date(2026, 12, 12), None))

  def test_no_schedule_no_banner(self):
    self.Task.objects.all().delete()
    self.assertNotContains(self.client.get("/"), "sched-banner")
