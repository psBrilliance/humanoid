"""Robot Lab tests. SSH to the Pi is faked: no test touches the bench.

Run: ROBOTLAB_DB=/tmp/x.sqlite3 .venv/bin/python manage.py test motors  (Django uses its own test DB anyway)
"""

import json
import math
import os
import tempfile
from pathlib import Path
from unittest import mock

from django.test import TestCase, override_settings
from django.urls import reverse

from . import analysis, runner
from .models import Motor, Run

TMP_MEDIA = Path(tempfile.mkdtemp(prefix="robotlab-test-media-"))


class FakePopen:
  """Stands in for `ssh kali <cmd>`: prints canned tool output."""

  outputs: list[str] = []
  commands: list[list[str]] = []

  def __init__(self, argv, **kw):
    FakePopen.commands.append(argv)
    text = FakePopen.outputs.pop(0) if FakePopen.outputs else ""
    self.stdout = iter(text.splitlines(keepends=True))
    self.returncode = 0

  def wait(self):
    return 0


def result_line(**kw) -> str:
  return "RESULT " + json.dumps(kw) + "\n"


@override_settings(MEDIA_ROOT=TMP_MEDIA, PI_CAN="")  # command lines checked on the old serial adapter; can0 tested explicitly
@mock.patch("motors.runner.pi_status_cached", new=lambda: {"reachable": True, "in_sync": True})  # no network in tests
@mock.patch.dict(os.environ, {"ROBOTLAB_INLINE": "1"})
@mock.patch("motors.runner.fetch_file", return_value=True)
@mock.patch("motors.runner.subprocess.Popen", FakePopen)
class RunnerTests(TestCase):
  def setUp(self):
    FakePopen.outputs, FakePopen.commands = [], []
    self.m = Motor.objects.create(label="M01", uid="576030020c323817", can_id=127)

  def test_params_are_range_checked_like_the_tool(self, _fetch):
    k = runner.KINDS["wiggle"]
    self.assertEqual(runner.clean_params(k, {"amp_deg": "10", "period": "4", "kp": "20", "kd": "0.5"})["amp_deg"], 10.0)
    with self.assertRaises(runner.ParamError):
      runner.clean_params(k, {"amp_deg": "10", "period": "4", "kp": "200", "kd": "0.5"})  # kp cap 150
    with self.assertRaises(runner.ParamError):  # 57 deg in 2 s = 1.57 rad/s peak, over the 1 rad/s cap
      runner.clean_params(k, {"amp_deg": "57", "period": "2", "kp": "20", "kd": "0.5"})
    with self.assertRaises(runner.ParamError):
      runner.clean_params(runner.KINDS["scale"], {"levels": "2,9", "hold": "6"})  # 9 > 8.5 N*m
    with self.assertRaises(runner.ParamError):
      runner.clean_params(runner.KINDS["spin"], {"rpm": "40", "seconds": "10"})
    with self.assertRaises(runner.ParamError):
      runner.clean_params(runner.KINDS["scan"], {"ids": "1-12; rm -rf ~"})

  def test_command_line(self, _fetch):
    k = runner.KINDS["wiggle"]
    p = runner.clean_params(k, {"amp_deg": "10", "period": "4", "kp": "20", "kd": "0.5", "arm_attached": "on"})
    cmd = runner.build_command(k, self.m, p, 7)
    self.assertIn("robstride_move.py wiggle --id 127 --ticks 4000 --amp 0.174533 --period 4.0 --kp 20.0 --kd 0.5", cmd)
    self.assertIn("--save runs/run_7.csv", cmd)
    self.assertNotIn("arm", cmd.split("wiggle")[1].replace("--amp", ""))  # info-only setting not passed
    s = runner.build_command(runner.KINDS["scale"], self.m, runner.clean_params(runner.KINDS["scale"], {}), 8)
    self.assertNotIn("--last-hold", s)  # 0 = same as the other steps
    self.assertIn("--dir +1", s)
    self.assertNotIn("--can", s)  # the serial AT adapter unless PI_CAN names an interface
    with self.settings(PI_CAN="can0"):
      self.assertIn("robstride_move.py --can can0 wiggle --id 127", runner.build_command(k, self.m, p, 7))

  def test_spin_needs_the_nothing_attached_box(self, _fetch):
    with self.assertRaises(runner.ParamError):
      runner.start("spin", self.m, {"rpm": "30", "seconds": "5"})
    FakePopen.outputs = ["spinning\n" + result_line(ok=True, exit=0, cmd="spin", rpm=28.6, torque_mean=0.15, csv="runs/run_1.csv")]
    run = runner.start("spin", self.m, {"rpm": "30", "seconds": "5", "confirm": "on"})
    run.refresh_from_db()
    self.assertEqual(run.status, "done")
    self.assertEqual(run.result["rpm"], 28.6)
    self.assertEqual(run.csv, f"runs/run_{run.pk}.csv")
    self.m.refresh_from_db()
    self.assertEqual(self.m.status, "testing")  # first test moves a new motor to testing

  def test_abort_and_failure_statuses(self, _fetch):
    FakePopen.outputs = ["ABORT: torque 4.2\n" + result_line(ok=False, exit=3, abort="torque +4.20 N*m > 4.0")]
    run = runner.start("wiggle", self.m, {})
    run.refresh_from_db()
    self.assertEqual(run.status, "aborted")
    self.assertIn("torque", run.abort_reason)
    FakePopen.outputs = ["ssh: connect to host kali: No route to host\n"]
    run = runner.start("status", self.m, {})
    run.refresh_from_db()
    self.assertEqual(run.status, "failed")
    self.assertIn("Couldn't reach the Pi", run.hint)
    FakePopen.outputs = ["  VBUS (no reply)\n" + result_line(ok=False, cmd="status", id=1, params={}, feedback=None)]
    run = runner.start("status", self.m, {})
    run.refresh_from_db()
    self.assertEqual(run.status, "done")
    self.assertIn("didn't answer", run.hint)
    self.assertNotIn("network", run.hint)
    FakePopen.outputs = ["ABORT\n" + result_line(ok=False, exit=3, abort="canTimeout did not stick; refusing to enable")]
    run = runner.start("wiggle", self.m, {})
    run.refresh_from_db()
    self.assertEqual(run.status, "aborted")
    self.assertIn("nothing moved", run.hint)
    FakePopen.outputs = ["CHECK: the yaw motor (1) turns it the other way\n" + result_line(
      ok=False, exit=1, cmd="hip-record", joint="yaw", joints={}, problems=["the yaw motor (1) turns it the other way"])]
    run = runner.start("hip-record", self.m, {})  # run 221: it finished; a check isn't an abort
    run.refresh_from_db()
    self.assertEqual(run.status, "done")
    FakePopen.outputs = ["refused: amp 2\n" + result_line(ok=False, exit=2)]
    run = runner.start("wiggle", self.m, {})
    run.refresh_from_db()
    self.assertEqual(run.status, "refused")

  def test_heat_soak(self, _fetch):
    k = runner.KINDS["soak"]
    with self.assertRaises(runner.ParamError):
      runner.clean_params(k, {"torque": "6.5"})  # over the 6 N*m continuous rating
    with self.assertRaises(runner.ParamError):
      runner.clean_params(k, {"minutes": "61"})
    with self.assertRaises(runner.ParamError):
      runner.start("soak", self.m, {"torque": "3.5", "minutes": "30"})  # the bench box must be ticked
    cmd = runner.build_command(k, self.m, runner.clean_params(k, {}), 9)
    self.assertIn("robstride_move.py soak --id 127 --ticks 4000 --torque 3.5 --minutes 30.0 --dir auto --search 11.5", cmd)
    lines = "".join(f"    {i / 2:5.1f} min  {30 + i:5.1f} C  torque  3.49 N*m  arm -0.05 deg\n" for i in range(4))
    FakePopen.outputs = [lines + result_line(
      ok=True, exit=0, cmd="soak", direction=-1, csv="runs/run_1.csv",
      levels=[{"asked": 3.5, "motor": 3.49, "hold_s": 1800.0, "temp_start": 25.0, "temp_end": 41.0, "hot_stop": False}],
      soak={"torque": 3.5, "minutes_asked": 30.0, "rate_end_c_per_min": 0.05, "rate_window_s": 300, "levelled": True})]
    run = runner.start("soak", self.m, {"confirm": "on"})
    run.refresh_from_db()
    self.assertEqual(run.status, "done")
    page = self.client.get(run.get_absolute_url()).content.decode()
    self.assertIn("levelled off", page)
    self.assertIn("25.0 → 41.0 C", page)
    from .analysis import key_numbers
    self.assertTrue(any(r["name"] == "Heat soak at 3.5 N*m" and "levelled off" in r["value"] for r in key_numbers(self.m)))

  def test_knee_swing(self, _fetch):
    k = runner.KINDS["knee-swing"]
    for bad in ({"speed_deg": "60"}, {"kp": "80"}, {"cycles": "11"}, {"margin_deg": "2"}, {"bolt": "glue"}):
      with self.assertRaises(runner.ParamError, msg=bad):
        runner.clean_params(k, bad)
    with self.assertRaises(runner.ParamError):
      runner.start("knee-swing", self.m, {})  # the bench box must be ticked
    cmd = runner.build_command(k, self.m, runner.clean_params(k, {"bolt": "real"}), 11)
    self.assertIn("robstride_move.py knee-swing --id 127 --ticks 4000 --speed 0.523599 --margin 0.139626 --cycles 3 "
                  "--kp 20.0 --save runs/run_11.csv", cmd)
    self.assertNotIn("bolt", cmd)  # recorded with the run only
    self._tool_accepts(cmd)
    FakePopen.outputs = ["  stop -1 at -5.2 deg from the start\n" + result_line(
      ok=True, exit=0, cmd="knee-swing", stop_neg_deg=-5.17, stop_pos_deg=110.17, range_deg=115.34, cad_range_deg=115.0,
      nearer_stop=-1, cycles=3, speed_deg_s=28.6, kp=20.0, swing_lo_deg=2.83, swing_hi_deg=102.17, worst_torque=0.24,
      worst_err_deg=0.67, torque_neg=-0.23, torque_pos=0.23, temp_start=24.0, temp_end=24.4, csv="runs/run_1.csv")]
    run = runner.start("knee-swing", self.m, {"confirm": "on"})
    run.refresh_from_db()
    self.assertEqual((run.status, run.params["bolt"]), ("done", "printed"))
    page = self.client.get(run.get_absolute_url()).content.decode()
    self.assertIn("range <b>115.34 deg</b> (CAD 115.0)", page)
    self.assertIn("that's the straight stop", page)
    # the Pi still has the old tool: argparse refuses the subcommand, the page says to click Update
    FakePopen.outputs = ["robstride_move.py: error: argument cmd: invalid choice: 'knee-swing' (choose from ...)\n"]
    run = runner.start("knee-swing", self.m, {"confirm": "on"})
    run.refresh_from_db()
    self.assertIn("Click Update", run.hint)

  def test_hip_swing(self, _fetch):
    k = runner.KINDS["hip-swing"]
    for bad in ({"speed_deg": "60"}, {"kp": "80"}, {"cycles": "11"}, {"margin_deg": "2"}):
      with self.assertRaises(runner.ParamError, msg=bad):
        runner.clean_params(k, bad)
    with self.assertRaises(runner.ParamError):
      runner.start("hip-swing", self.m, {})  # the bench box must be ticked
    cmd = runner.build_command(k, self.m, runner.clean_params(k, {}), 13)
    self.assertIn("robstride_move.py hip-swing --id 127 --ticks 4000 --speed 0.349066 --margin 0.139626 --cycles 3 "
                  "--kp 20.0 --save runs/run_13.csv", cmd)
    self._tool_accepts(cmd)
    FakePopen.outputs = [result_line(
      ok=True, exit=0, cmd="hip-swing", stop_neg_deg=-110.1, stop_pos_deg=5.1, range_deg=115.2, cad_range_deg=115.0,
      nearer_stop=1, weight_level_nm=1.15, weight_fit_rms=0.11, friction_nm=0.16, hang_deg=-0.1, fit_samples=2318,
      cycles=3, speed_deg_s=20.0, kp=20.0, swing_lo_deg=-102.1, swing_hi_deg=-2.9, worst_torque=0.81, worst_torque_total=1.6,
      park_deg=-2.9, worst_err_deg=0.8, torque_neg=-0.2, torque_pos=0.2, temp_start=24.0, temp_end=24.5, csv="runs/run_1.csv")]
    run = runner.start("hip-swing", self.m, {"confirm": "on"})
    run.refresh_from_db()
    self.assertEqual(run.status, "done")
    page = self.client.get(run.get_absolute_url()).content.decode()
    self.assertIn("The leg's weight: <b>1.15 N*m</b>", page)
    self.assertIn("beyond the weight (1.6 in all)", page)
    self.assertIn("parked at -2.9 deg", page)

  def test_knee_soak(self, _fetch):
    k = runner.KINDS["knee-soak"]
    for bad in ({"torque": "6.5"}, {"minutes": "61"}, {"dir": "auto"}, {"cooling": "ice"}):
      with self.assertRaises(runner.ParamError, msg=bad):
        runner.clean_params(k, bad)
    with self.assertRaises(runner.ParamError):
      runner.start("knee-soak", self.m, {})  # the bench box must be ticked
    cmd = runner.build_command(k, self.m, runner.clean_params(k, {"cooling": "noctua"}), 12)
    self.assertIn("robstride_move.py knee-soak --id 127 --ticks 4000 --torque 3.5 --minutes 30.0 --dir +1 --save runs/run_12.csv", cmd)
    self.assertNotIn("cooling", cmd)
    self._tool_accepts(cmd)
    lines = "".join(f"    {i / 2:5.1f} min  {30 + i:5.1f} C  torque  3.49 N*m  arm +0.05 deg\n" for i in range(4))
    for cooling, t_end in (("none", 44.0), ("noctua", 36.5)):
      FakePopen.outputs = [lines + result_line(
        ok=True, exit=0, cmd="knee-soak", direction=1, taut_deg=55.2, csv="runs/run_1.csv",
        levels=[{"asked": 3.5, "motor": 3.49, "hold_s": 1800.0, "temp_start": 25.0, "temp_end": t_end, "hot_stop": False}],
        soak={"torque": 3.5, "minutes_asked": 30.0, "rate_end_c_per_min": 0.04, "rate_window_s": 300, "levelled": True})]
      run = runner.start("knee-soak", self.m, {"confirm": "on", "cooling": cooling})
      run.refresh_from_db()
      self.assertEqual(run.status, "done")
    page = self.client.get(run.get_absolute_url()).content.decode()
    self.assertIn("Pressed the shin on the +1 stop", page)
    self.assertIn("shroud + Noctua 4010 fan", page)
    self.assertIn("25.0 → 36.5 C", page)
    from .analysis import key_numbers
    names = [r["name"] for r in key_numbers(self.m)]
    self.assertIn("Knee heat soak at 3.5 N*m, no shroud, no fan", names)  # one row per cooling option, side by side
    self.assertIn("Knee heat soak at 3.5 N*m, shroud + Noctua 4010 fan", names)

  def _tool_accepts(self, cmd: str):
    """The real robstride_move.py parses the app's command line (stub serial; stops before opening the port)."""
    import shlex
    import signal
    import sys
    import types
    from django.conf import settings
    argv = shlex.split(cmd.split("&&", 1)[1])
    sys.path.insert(0, str(settings.TOOLS_DIR))
    saved = {s: signal.getsignal(s) for s in (signal.SIGTERM, signal.SIGHUP)}
    try:
      with mock.patch.dict(sys.modules, {"serial": types.ModuleType("serial")}):
        import robstride_move as rm

        class Parsed(Exception):
          pass

        with mock.patch.object(rm.at, "Bus", side_effect=Parsed), mock.patch.object(sys, "argv", [argv[2], "--port", "x", *argv[3:]]):
          with self.assertRaises(Parsed):
            rm.main()
    finally:
      sys.path.remove(str(settings.TOOLS_DIR))
      sys.modules.pop("robstride_move", None)
      sys.modules.pop("robstride_at", None)
      for s, h in saved.items():
        signal.signal(s, h)

  def test_one_run_at_a_time(self, _fetch):
    Run.objects.create(kind="wiggle", motor=self.m, status="running", pid=os.getpid())
    with self.assertRaises(RuntimeError):
      runner.start("status", self.m, {})

  def test_dead_worker_releases_the_bench(self, _fetch):
    stale = Run.objects.create(kind="wiggle", motor=self.m, status="running", pid=999999)
    self.assertIsNone(runner.busy())
    stale.refresh_from_db()
    self.assertEqual(stale.status, "failed")

  def test_set_id_updates_the_motor(self, _fetch):
    FakePopen.outputs = [result_line(ok=True, exit=0, cmd="set-id", old_id=127, new_id=1, uid=self.m.uid)]
    run = runner.start("set-id", self.m, {"new_id": "1"})
    self.assertIn("set-id --id 127 --new-id 1", run.command)
    self.m.refresh_from_db()
    self.assertEqual(self.m.can_id, 1)
    self.assertTrue(self.m.events.filter(kind="id_changed").exists())

  def test_register_from_a_scan(self, _fetch):
    self.m.can_id = 1
    self.m.save()
    FakePopen.outputs = [result_line(ok=True, exit=0, cmd="set-id", old_id=127, new_id=2, uid="aaaa000011112222")]
    r = self.client.post(reverse("register"), {"uid": "aaaa000011112222", "current_id": "127", "label": "M02", "new_id": "2"})
    new = Motor.objects.get(uid="aaaa000011112222")
    self.assertEqual(new.can_id, 2)
    self.assertRedirects(r, Run.objects.get(kind="set-id").get_absolute_url(), fetch_redirect_response=False)

  def test_scan_page_offers_register_for_unknown_chips(self, _fetch):
    FakePopen.outputs = [result_line(cmd="scan", ok=True, motors=[{"id": 127, "uid": self.m.uid}, {"id": 127, "uid": "bbbb"}])]
    run = runner.start("scan", None, {"ids": "1-127"})
    page = self.client.get(run.get_absolute_url()).content.decode()
    self.assertIn("M01", page)
    self.assertIn('name="uid" value="bbbb"', page)

  @mock.patch("motors.runner.subprocess.run")
  def test_stop_disables_every_known_id(self, sprun, _fetch):
    self.m.can_id = 3
    self.m.save()
    sprun.return_value = mock.Mock(returncode=0, stdout=result_line(cmd="disable", ok=True, ids=[3, 127], answered=[]), stderr="")
    stuck = Run.objects.create(kind="wiggle", motor=self.m, status="running", pid=os.getpid())
    with mock.patch("motors.runner.time.sleep"), mock.patch("motors.runner.time.monotonic", side_effect=[0, 10, 50, 50]):
      stop = runner.stop_all()  # still running 10 s in: it waits (the tool brakes the leg down first); 50: gives up
    self.assertIn("pkill -TERM", sprun.call_args_list[0].args[0][-1])
    self.assertIn("disable --ids 3,127", stop.command)
    self.assertNotIn("--can", stop.command)
    stuck.refresh_from_db()
    self.assertEqual(stuck.status, "aborted")
    with self.settings(PI_CAN="can0"), mock.patch("motors.runner.time.sleep"), \
         mock.patch("motors.runner.time.monotonic", side_effect=[0, 10]):
      stop = runner.stop_all()  # the Stop button talks through the same adapter as the runs
    self.assertIn("robstride_at.py --can can0 disable --ids 3,127", stop.command)

  @mock.patch("motors.runner.subprocess.run")
  def test_stop_waits_for_the_brake_before_disabling(self, sprun, _fetch):  # the builder, 2026-12-12: a brake, not a power off
    sprun.return_value = mock.Mock(returncode=0, stdout=result_line(cmd="disable", ok=True, ids=[127], answered=[]), stderr="")
    braking = Run.objects.create(kind="leg-walk6", motor=self.m, status="running", pid=os.getpid())
    order = []

    def sleep(_s):  # the tool finishes braking 12 s in (on the Pi, after SIGTERM)
      if "tool done" not in order:
        Run.objects.filter(pk=braking.pk).update(status="failed")
        order.append("tool done")
    sprun.side_effect = lambda argv, **k: (order.append(argv[-1].split()[0] if "pkill" in argv[-1] else "disable"),
                                           sprun.return_value)[1]
    with mock.patch("motors.runner.time.sleep", side_effect=sleep), \
         mock.patch("motors.runner.time.monotonic", side_effect=[0, 12, 12, 12]):
      runner.stop_all()
    self.assertEqual(order, ["pkill", "tool done", "disable"])  # the disable sweep only after the brake
    braking.refresh_from_db()
    self.assertEqual(braking.status, "failed")  # it ended by itself (not marked aborted by the button)
    self.assertGreaterEqual(runner.STOP_BRAKE_WAIT_S, 30)

  def test_pages_render(self, _fetch):
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      for url in (reverse("dashboard"), reverse("motor", args=[self.m.pk]), reverse("runs"), reverse("intake"),
                  reverse("run_new", args=[self.m.pk, "scale"]), reverse("run_new", args=[self.m.pk, "spin"]),
                  reverse("run_new", args=[self.m.pk, "soak"]), reverse("run_new", args=[self.m.pk, "knee-swing"]),
                  reverse("run_new", args=[self.m.pk, "knee-soak"])):
        self.assertEqual(self.client.get(url).status_code, 200, url)

  def test_chat_link_in_header(self, _fetch):
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}), \
         self.settings(CHAT_URL="https://claude.ai/code/session_test"):
      page = self.client.get(reverse("plan")).content.decode()
    self.assertIn('href="https://claude.ai/code/session_test" target="_blank"', page)


@override_settings(PI_CAN="")
class AnkleSwingTests(TestCase):
  def test_command_and_page(self):
    m = Motor.objects.create(label="M04", uid="aa04", can_id=4)
    k = runner.KINDS["ankle-swing"]
    for bad in ({"kp": "40"}, {"cycles": "6"}, {"speed_deg": "25"}, {"margin_deg": "2"}, {"span": "huge"}):
      with self.assertRaises(runner.ParamError, msg=bad):
        runner.clean_params(k, bad)
    with self.assertRaises(runner.ParamError):  # powered only: the ankle from a recording (2026-12-12)
      runner.clean_params(k, {})
    rec = Run.objects.create(kind="foot-record", motor=m, status="done")
    cmd = runner.build_command(k, m, runner.clean_params(k, {"from_run": str(rec.pk)}), 41)
    self.assertIn("robstride_move.py ankle-swing --id 4 --ticks 4000 --lo-id 5 --span small --speed 0.150098 --cycles 2 "
                  f"--kp 15.0 --margin 0.139626 --from-csv runs/run_{rec.pk}.csv --save runs/run_41.csv", cmd)
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      self.assertEqual(self.client.get(reverse("run_new", args=[m.pk, "ankle-swing"])).status_code, 200)
      run = Run.objects.create(kind="ankle-swing", motor=m, status="done", result={
        "ankle_sign": [1.0, -1.0], "ankle_ratio": {"hi": 1.02, "lo": 0.98},
        "ankle_stops_deg": {"toe-up": [-35.6, 0.2], "toe-down": [19.4, -0.1], "outer-up": [0.3, 14.2]},
        "ankle_pitch_band_deg": [-15.0, 10.0], "ankle_roll_band_deg": [-6.0, 6.0], "sweep_s": 23.4, "cycles": 2, "kp": 15.0,
        "foot_worst_err_deg": 1.1, "M04_peak_torque": 0.6, "M05_peak_torque": 0.5, "M04_worst_err_deg": 1.2,
        "M05_worst_err_deg": 1.0, "loop_hz": 99.5, "missed_M04": 0, "missed_M05": 0, "ticks": 2500, "max_reply_ms": 4.4,
        "temp_M04": 27.0, "temp_M05": 26.5})
      page = self.client.get(reverse("run", args=[run.pk])).content.decode()
    self.assertIn("toe up <b>-35.6 deg</b>", page)
    self.assertIn("outer edge up roll <b>14.2</b>", page)
    self.assertIn("The foot followed within <b>1.1 deg</b>", page)


@override_settings(PI_CAN="")
class LegWalkTests(TestCase):
  def test_command_and_page(self):
    m = Motor.objects.create(label="M02", uid="aa02", can_id=2)
    k = runner.KINDS["leg-walk"]
    for bad in ({"slow": "5"}, {"cycles": "11"}, {"kp": "60"}, {"knee_id": "0"}):
      with self.assertRaises(runner.ParamError, msg=bad):
        runner.clean_params(k, bad)
    cmd = runner.build_command(k, m, runner.clean_params(k, {}), 21)
    self.assertIn("robstride_move.py leg-walk --id 2 --ticks 4000 --knee-id 3 --span walk --slow 8.0 --cycles 2 --kp 20.0 --save runs/run_21.csv", cmd)
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      self.assertEqual(self.client.get(reverse("run_new", args=[m.pk, "leg-walk"])).status_code, 200)
      run = Run.objects.create(kind="leg-walk", motor=m, status="done", result={
        "knee_range_deg": 117.1, "knee_cad_range_deg": 115.0, "hip_range_deg": 105.2, "hip_weight_level_nm": 1.41,
        "hip_weight_fit_rms": 0.13, "cycles": 2, "stride_s": 6.9, "slow": 8.0, "kp": 20.0, "hip_worst_err_deg": 0.8,
        "hip_rms_err_deg": 0.4, "hip_worst_torque": 0.7, "knee_worst_err_deg": 0.8, "knee_rms_err_deg": 0.4,
        "knee_worst_torque": 0.8, "loop_hz": 99.6, "missed_hip": 0, "missed_knee": 1, "ticks": 1700, "max_reply_ms": 3.1,
        "temp_hip": 28.0, "temp_knee": 31.0, "knee_id": 3})
      page = self.client.get(reverse("run", args=[run.pk])).content.decode()
    self.assertIn("Walked <b>2 strides of 6.9 s</b>", page)
    self.assertIn("99.6 Hz", page)

  def test_leg_d_page(self):
    m = Motor.objects.create(label="M02", uid="aa02", can_id=2)
    run = Run.objects.create(kind="leg-walk", motor=m, status="done", result={
      "leg": "D", "knee_weight_level_nm": 1.165, "knee_hang_deg": -14.5, "knee_friction_nm": 0.13, "knee_fit_rms": 0.11,
      "hip_weight_level_nm": 5.05, "hip_hang_deg": -9.2, "hip_friction_nm": 0.14, "hip_fit_rms": 0.1,
      "knee_follow_rms": 0.12, "cycles": 2, "stride_s": 6.9, "slow": 8.0, "kp": 20.0, "ticks": 1547, "loop_hz": 100.0})
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      page = self.client.get(reverse("run", args=[run.pk])).content.decode()
    self.assertIn("Shin + ankle motors + foot", page)
    self.assertIn("<b>5.05 N*m</b>", page)
    self.assertIn("<b>0.12 N*m</b> RMS", page)
    self.assertIn("ankle motors stay OFF", runner.KINDS["leg-walk"].help)
    self.assertIn("photo", runner.KINDS["leg-walk"].confirm)

  def test_walk_ladder(self):
    m = Motor.objects.create(label="M02", uid="aa02", can_id=2)
    k = runner.KINDS["walk-ladder"]
    cmd = runner.build_command(k, m, runner.clean_params(k, {}), 31)
    self.assertIn("robstride_move.py leg-walk --id 2 --ticks 4000 --knee-id 3 --span walk --ladder 8,6,4,3,2,1.5,1 --cycles 3 "
                  "--kp 20.0 --save runs/run_31.csv", cmd)
    cmd = runner.build_command(k, m, runner.clean_params(k, {"span": "full"}), 32)
    self.assertIn("--span full", cmd)
    rung = {"slow": 8.0, "stride_s": 6.88, "knee_peak_speed": 0.61, "hip_worst_err_deg": 0.8, "hip_rms_err_deg": 0.4,
            "knee_worst_err_deg": 0.8, "knee_rms_err_deg": 0.4, "hip_p99_torque": 0.45, "knee_p99_torque": 0.4,
            "hip_peak_torque": 1.5, "knee_peak_torque": 0.6, "late_pct": 0.0, "loop_hz": 100.0}
    run = Run.objects.create(kind="walk-ladder", motor=m, status="done", result={
      "rungs": [rung, {**rung, "slow": 4.0}], "top_slow": 4.0, "stopped_because": "the next speed would stray about 9.1 deg",
      "ticks": 900, "cycles": 3, "stride_s": 3.44, "slow": 4.0, "kp": 20.0})
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      page = self.client.get(reverse("run", args=[run.pk])).content.decode()
    self.assertIn("Speed by speed", page)
    self.assertIn("Stopped climbing at <b>4.0x slower</b>", page)

  def test_bus_test(self):
    m = Motor.objects.create(label="M02", uid="aa02", can_id=2)
    k = runner.KINDS["bus-test"]
    with self.assertRaises(runner.ParamError):
      runner.clean_params(k, {"seconds": "20"})
    cmd = runner.build_command(k, m, runner.clean_params(k, {}), 30)
    self.assertIn("robstride_move.py bus-test --id 2 --ticks 4000 --with 3 --rates 100,200,333 --seconds 3.0", cmd)
    run = Run.objects.create(kind="bus-test", motor=m, status="done", result={"ids": [2, 3], "bus": [
      {"rate": 100.0, "together": False, "achieved_hz": 99.8, "ticks": 300, "motors": [
        {"id": 2, "missed_pct": 0.0, "p50_ms": 2.2, "p90_ms": 3.4, "max_ms": 4.6},
        {"id": 3, "missed_pct": 11.0, "p50_ms": 4.3, "p90_ms": 4.8, "max_ms": 4.9}]}]})
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      page = self.client.get(reverse("run", args=[run.pk])).content.decode()
    self.assertIn("one by one", page)
    self.assertIn("11.0%", page)

  def test_walk_series(self):
    rows = ["tag,t_cmd,target,vff,kp,kd,tff,t_fb,pos,vel,torque,temp", "knee:ramp,0,1,0,0,0,0,0.001,1,0,0,25"]
    for i in range(10):
      t = 1 + i * 0.01
      rows += [f"walk:hip,{t},{0.5 + i * 0.01},0,20,0.5,1.0,{t + 0.001},{0.5 + i * 0.01},0,1.0,26",
               f"walk:knee,{t},{0.3 - i * 0.01},0,20,0.5,0,{t + 0.002},{0.3 - i * 0.01},0,0.2,27"]
    path = TMP_MEDIA / "runs" / "walk.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(rows) + "\n")
    with override_settings(MEDIA_ROOT=TMP_MEDIA):
      s = analysis.series(Run(kind="leg-walk", csv="runs/walk.csv"))
    self.assertEqual(len(s["time"]), 10)
    self.assertAlmostEqual(s["pos"][-1], math.degrees(0.09), places=2)
    self.assertAlmostEqual(s["knee_pos"][-1], -math.degrees(0.09), places=2)
    self.assertEqual(s["knee_torque"][0], 0.2)


@override_settings(PI_CAN="")
class PiStatusTests(TestCase):
  def test_status_endpoint(self):
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": False}):
      d = self.client.get(reverse("pi_status")).json()
      page = self.client.get(reverse("dashboard")).content.decode()
    self.assertEqual(d, {"reachable": True, "in_sync": False})
    self.assertIn('id="pi-sync" class="bad">out of date', page)
    self.assertIn('id="pistatus"', page)

  def tearDown(self):
    runner._PI_CACHE.clear()

  def test_rechecks_after_a_deploy(self):
    """Run #133: the Update (in its own worker process) put the tools in sync, but the web process kept showing its
    cached "out of date" until the 30 s refresh came round. A deploy finishing after the last check forces a re-check."""
    from datetime import timedelta

    from django.utils import timezone

    old = {"reachable": True, "in_sync": False, "local": {}, "remote": {}}
    runner._PI_CACHE.update(t=runner.time.monotonic(), v=old, wall=timezone.now() - timedelta(seconds=5))
    lines = "".join(f"{runner._md5(runner.settings.TOOLS_DIR / f)}  {f}\n" for f in runner.settings.TOOL_FILES)
    with mock.patch("motors.runner.subprocess.run", return_value=mock.Mock(returncode=0, stdout=lines)) as sprun:
      self.assertFalse(runner.pi_status_cached()["in_sync"])  # no deploy since: the cached value, no SSH
      sprun.assert_not_called()
      Run.objects.create(kind="deploy", status="done", finished=timezone.now())
      self.assertTrue(runner.pi_status_cached()["in_sync"])  # re-checked at once
      self.assertEqual(sprun.call_count, 1)
      self.assertTrue(runner.pi_status_cached()["in_sync"])  # and only once
      self.assertEqual(sprun.call_count, 1)


@override_settings(PI_CAN="")
class AnalysisTests(TestCase):
  def test_friction_fit(self):
    sweeps = [{"v": v, "vel": v, "torque": 0.15 * (1 if v > 0 else -1) + 0.02 * v} for v in (-1, -0.5, -0.1, 0.1, 0.5, 1)]
    fit = analysis.friction_fit(sweeps)
    self.assertAlmostEqual(fit["coulomb"], 0.15, places=3)
    self.assertAlmostEqual(fit["viscous"], 0.02, places=3)

  def test_scale_readings_to_torque(self):
    m = Motor.objects.create(label="M09", uid="cc")
    run = Run.objects.create(motor=m, kind="scale", params={"arm": "0.10"}, status="done",
                             result={"arm_m": 0.1, "levels": [{"asked": 6.0, "motor": 6.05}], "scale_kg": {"0": 6.1}})
    (row,) = analysis.torque_check(run)
    self.assertAlmostEqual(row["scale_nm"], 5.98, places=2)
    self.assertAlmostEqual(row["error_pct"], 1.1, places=1)  # (6.05 - 5.984) / 5.984


@override_settings(PI_CAN="")
class LegWalk4Tests(TestCase):
  def test_command_and_page(self):
    m = Motor.objects.create(label="M02", uid="aa02", can_id=2)
    k = runner.KINDS["leg-walk4"]
    for bad in ({"slow": "5"}, {"cycles": "11"}, {"kp": "60"}, {"ankle_kp": "40"}, {"rate": "300"}, {"send": "burst"},
                {"hi_id": "0"}):
      with self.assertRaises(runner.ParamError, msg=bad):
        runner.clean_params(k, bad)
    with self.assertRaises(runner.ParamError):  # powered only: the ankle from a recording (2026-12-12)
      runner.clean_params(k, {})
    rec = Run.objects.create(kind="foot-record", motor=Motor.objects.create(label="M04", uid="aa04", can_id=4), status="done")
    cmd = runner.build_command(k, m, runner.clean_params(k, {"from_run": str(rec.pk)}), 31)
    self.assertIn("robstride_move.py leg-walk4 --id 2 --ticks 4000 --knee-id 3 --hi-id 4 --lo-id 5 --slow 8.0 --cycles 2 "
                  f"--kp 20.0 --ankle-kp 15.0 --rate 200 --send together --from-csv runs/run_{rec.pk}.csv --save runs/run_31.csv", cmd)
    self.assertIn("leg-walk4", runner.MOTOR_TESTS)
    self.assertIn("photo", k.confirm)
    self.assertIn("NEW D5", k.confirm)
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      self.assertEqual(self.client.get(reverse("run_new", args=[m.pk, "leg-walk4"])).status_code, 200)
      run = Run.objects.create(kind="leg-walk4", motor=m, status="done", result={
        "leg": "D", "ankle_stops_deg": {"toe-up": [-35.4, 0.2], "toe-down": [19.8, 0.0], "outer-up": [0.3, 14.6]},
        "ankle_sign": [1.0, -1.0], "foot_hung_deg": [-12.0, 1.0], "foot_pitch_band_deg": [-20.6, -9.6],
        "foot_roll_band_deg": [-1.1, 4.1], "group": 2, "rate_hz": 50.0, "knee_weight_level_nm": 1.6,
        "hip_weight_level_nm": 5.6, "cycles": 2, "stride_s": 6.9, "slow": 8.0, "kp": 20.0, "ticks": 774, "loop_hz": 50.0,
        "hip_worst_err_deg": 0.5, "knee_worst_err_deg": 0.6, "foot_worst_err_deg": 0.7, "M04_peak_torque": 0.61,
        "M05_peak_torque": 0.76, "M04_worst_err_deg": 0.4, "M05_worst_err_deg": 0.5, "missed_M04": 0, "missed_M05": 0,
        "temp_M04": 26.0, "temp_M05": 26.5})
      page = self.client.get(reverse("run", args=[run.pk])).content.decode()
    self.assertIn("toe up <b>-35.4 deg</b>", page)
    self.assertIn("sent in pairs at 50.0 Hz", page)
    self.assertIn("The foot followed its path within <b>0.7 deg</b>", page)
    self.assertIn("Walked <b>2 strides of 6.9 s</b>", page)

  def test_six_motor_walk_command_and_page(self):  # 2026-12-12: leg D on the new hip, all six motors
    m = Motor.objects.create(label="M02", uid="aa02", can_id=2)
    k = runner.KINDS["leg-walk6"]
    for bad in ({"slow": "5"}, {"cycles": "11"}, {"kp": "60"}, {"ankle_kp": "40"}, {"rate": "333"}, {"roll_id": "0"}):
      with self.assertRaises(runner.ParamError, msg=bad):
        runner.clean_params(k, bad)
    with self.assertRaises(runner.ParamError):  # powered only: the ankle from a recording (run 233, 2026-12-12)
      runner.clean_params(k, {})
    rec = Run.objects.create(kind="foot-record", motor=Motor.objects.create(label="M04", uid="aa04", can_id=4), status="done")
    cmd = runner.build_command(k, m, runner.clean_params(k, {"from_run": str(rec.pk)}), 41)
    self.assertIn("robstride_move.py leg-walk6 --id 2 --ticks 4000 --knee-id 3 --hi-id 4 --lo-id 5 --roll-id 6 --yaw-id 1 "
                  f"--slow 8.0 --cycles 2 --kp 20.0 --ankle-kp 15.0 --rate 167 --from-csv runs/run_{rec.pk}.csv "
                  "--save runs/run_41.csv", cmd)
    self.assertIn("hands off the leg throughout", k.confirm)
    self.assertIn("on the brake", k.help)
    self.assertIn("leg-walk6", runner.MOTOR_TESTS)
    self.assertNotIn("photo", k.confirm)  # the set-up is hip-feel's (the builder, 2026-12-12)
    self.assertIn("STAND OFF TO THE SIDE", k.confirm)
    res = {"leg": "D", "hip": "H1-H12", "yaw_start_deg": 8.1, "yaw_in_stop_from_start_deg": 38.1, "yaw_friction_nm": 0.15,
           "knee_weight_level_nm": 1.15, "hip_weight_level_nm": 6.0, "roll_weight_level_nm": 7.37, "hip_band_deg": [-2.9, 22.5],
           "knee_band_deg": [20.6, 52.0], "roll_band_deg": [-3.4, -0.8], "yaw_band_deg": [0.6, 5.8],
           "foot_pitch_band_deg": [-20.6, -9.6], "foot_roll_band_deg": [-1.1, 4.1], "rate_hz": 167.0, "cycles": 2,
           "stride_s": 6.9, "slow": 8.0, "kp": 20.0, "ticks": 2582, "loop_hz": 167.0, "late_pct": 0.0, "max_reply_ms": 3.7,
           "foot_worst_err_deg": 0.7}
    for n in ("hip", "knee", "roll", "yaw", "M04", "M05"):
      res.update({f"{n}_worst_err_deg": 0.3, f"{n}_rms_err_deg": 0.2, f"{n}_p99_torque": 0.35, f"{n}_worst_torque": 0.7,
                  f"{n}_peak_torque": 1.1, f"missed_{n}": 0, f"temp_{n}": 27.0})
    run = Run.objects.create(kind="leg-walk6", motor=m, status="done", result=res)
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      self.assertEqual(self.client.get(reverse("run_new", args=[m.pk, "leg-walk6"])).status_code, 200)
      page = self.client.get(reverse("run", args=[run.pk])).content.decode()
    self.assertIn("the toe started\n  <b>8.1 deg</b>", page)
    self.assertIn("<b>7.37 N*m</b> to hold it out level", page)
    self.assertIn("hip roll -3.4 to -0.8", page)
    self.assertIn("<td>Hip yaw (M01)</td><td>0.3 / 0.2 deg</td>", page)
    self.assertIn("Walked <b>2 strides of 6.9 s</b>", page)

  def test_walk6_ladder(self):  # 2026-12-12: all six faster and faster (after run 238)
    m = Motor.objects.create(label="M02", uid="aa02", can_id=2)
    k = runner.KINDS["walk6-ladder"]
    self.assertIn("walk6-ladder", runner.MOTOR_TESTS)
    with self.assertRaises(runner.ParamError):  # powered only, like the walk
      runner.clean_params(k, {})
    rec = Run.objects.create(kind="foot-record", motor=Motor.objects.create(label="M04", uid="aa04", can_id=4), status="done")
    cmd = runner.build_command(k, m, runner.clean_params(k, {"from_run": str(rec.pk)}), 42)
    self.assertIn("robstride_move.py leg-walk6 --id 2 --ticks 4000 --knee-id 3 --hi-id 4 --lo-id 5 --roll-id 6 --yaw-id 1 "
                  f"--ladder 8,6,4,3,2,1.5,1 --cycles 3 --kp 20.0 --ankle-kp 15.0 --rate 167 --from-csv runs/run_{rec.pk}.csv "
                  "--save runs/run_42.csv", cmd)
    self.assertIn("STAND OFF TO THE SIDE", k.confirm)
    self.assertIn("STOP brakes the leg down", k.help)
    g = {f"{n}_{x}": 0.4 for n in ("hip", "knee", "roll", "yaw", "M04", "M05") for x in ("worst_err_deg", "p99_torque", "peak_torque")}
    res = {"leg": "D", "ticks": 900, "cycles": 3, "stride_s": 1.29, "slow": 1.5, "top_slow": 1.5, "loop_hz": 167.0,
           "stopped_because": "the next speed would have the hip 1.57 N*m beyond weight + acceleration (99% of ticks)",
           "rungs": [dict(g, slow=8.0, stride_s=6.88, foot_worst_err_deg=0.7, late_pct=0.0, loop_hz=167.0),
                     dict(g, slow=1.5, stride_s=1.29, foot_worst_err_deg=0.9, late_pct=0.0, loop_hz=167.0)]}
    run = Run.objects.create(kind="walk6-ladder", motor=m, status="done", result=res)
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      self.assertEqual(self.client.get(reverse("run_new", args=[m.pk, "walk6-ladder"])).status_code, 200)
      page = self.client.get(reverse("run", args=[run.pk])).content.decode()
    self.assertIn("Speed by speed", page)
    self.assertIn("<td>1.5x</td><td>1.29 s</td>", page)
    self.assertIn("Stopped climbing at <b>1.5x slower</b>: the next speed would have the hip", page)

  def test_bus_table_shows_pairs_and_a_lost_motor(self):
    m = Motor.objects.create(label="M02", uid="aa02", can_id=2)
    mot = lambda i: {"id": i, "missed_pct": 0.0, "p50_ms": 2.2, "p90_ms": 2.5, "max_ms": 3.0}  # noqa: E731
    run = Run.objects.create(kind="bus-test", motor=m, status="done", result={"ids": [2, 3, 4, 5], "bus": [
      {"rate": 50.0, "together": False, "send": "pairs", "achieved_hz": 50.0, "ticks": 150, "motors": [mot(i) for i in (2, 3, 4, 5)]},
      {"rate": 50.0, "together": True, "send": "together", "achieved_hz": 50.0, "ticks": 20, "lost": 5,
       "motors": [mot(i) for i in (2, 3, 4, 5)]}]})
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      page = self.client.get(reverse("run", args=[run.pk])).content.decode()
    self.assertIn("in pairs", page)
    self.assertIn("<b>id 5 went silent</b>", page)


@override_settings(PI_CAN="")
class FootRecordTests(TestCase):
  def test_command_and_page(self):
    m = Motor.objects.create(label="M04", uid="aa04", can_id=4)
    k = runner.KINDS["foot-record"]
    self.assertFalse(k.moves)
    for bad in ({"seconds": "5"}, {"seconds": "400"}, {"lo_id": "0"}):
      with self.assertRaises(runner.ParamError, msg=bad):
        runner.clean_params(k, bad)
    cmd = runner.build_command(k, m, runner.clean_params(k, {}), 41)
    self.assertIn("robstride_move.py foot-record --id 4 --lo-id 5 --seconds 60.0 --save runs/run_41.csv", cmd)
    self.assertIn("foot-record", runner.MOTOR_TESTS)
    run = Run.objects.create(kind="foot-record", motor=m, status="done", result={
      "seconds": 60.0, "samples": 1180, "M04_range_deg": [-80.1, -2.3], "M05_range_deg": [-90.0, 25.0], "cover_pitch": 1.02,
      "cover_roll": 0.97, "free_stops_deg": {"toe-up": -35.0, "toe-down": 23.4, "inner-up": -14.6, "outer-up": 15.1},
      "free_level_deg": [-45.2, -50.3], "free_fit_rms_deg": 0.4})
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      self.assertEqual(self.client.get(reverse("run_new", args=[m.pk, "foot-record"])).status_code, 200)
      page = self.client.get(reverse("run", args=[run.pk])).content.decode()
    self.assertIn("toe down went to <b>23.4 deg</b>", page)
    self.assertIn("M04 <b>-80.1 .. -2.3 deg</b>", page)


@override_settings(PI_CAN="", MEDIA_ROOT=TMP_MEDIA)
class HipRecordTests(TestCase):
  """hip-record (2026-12-12): the hip moved by hand, read only."""

  def test_command_page_and_chart(self):
    m = Motor.objects.create(label="M01", uid="aa01", can_id=1)
    k = runner.KINDS["hip-record"]
    self.assertFalse(k.moves)
    self.assertIsNone(k.ticks)
    for bad in ({"step_seconds": "5"}, {"roll_id": "0"}, {"knee_id": "200"}):
      with self.assertRaises(runner.ParamError, msg=bad):
        runner.clean_params(k, bad)
    cmd = runner.build_command(k, m, runner.clean_params(k, {}), 52)
    self.assertIn("robstride_move.py hip-record --id 1 --joint auto --yaw-id 1 --roll-id 6 --pitch-id 2 --knee-id 3 "
                  "--step-seconds 45.0 --save runs/run_52.csv", cmd)
    m6 = Motor.objects.create(label="M06", uid="aa06", can_id=6)
    self.assertIn("hip-record --id 6 --joint auto", runner.build_command(k, m6, runner.clean_params(k, {}), 53))
    self.assertIn("hip-record", runner.MOTOR_TESTS)
    run = Run.objects.create(kind="hip-record", motor=m, status="done", result={
      "joints": {"yaw": {"turns": "cad", "motor_sign": 1, "stops_deg": [-31.0, 43.0], "cad_stops_deg": [-30.0, 42.0],
                         "range_deg": 74.0, "cad_range_deg": 72.0, "held": [True, True], "motor_moves_deg": [-31.0, 43.0],
                         "start_from_cad_zero_deg": 41.5},
                 "roll": {"turns": "not moved", "held": [False, False], "motor_moves_deg": [0.2, -0.1]}},
      "problems": ["the roll motor (6) hardly turned (0 deg) while the roll was moved: is it connected to the leg "
                   "(is H3 screwed to H1 and H2? HIP_ASSEMBLY.md step 6 / 8), or was the roll not moved?"]})
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      self.assertEqual(self.client.get(reverse("run_new", args=[m.pk, "hip-record"])).status_code, 200)
      page = self.client.get(reverse("run", args=[run.pk])).content.decode()
    self.assertIn("the CAD's way (1)", page)
    self.assertIn("-31.0 / 43.0", page)
    self.assertIn("41.5 from straight", page)
    self.assertIn("<b>not moved</b>", page)
    self.assertIn("is H3 screwed to H1 and H2?", page)
    rows = ["tag,t_cmd,target,vff,kp,kd,tff,t_fb,pos,vel,torque,temp"]
    for i in range(10):
      t = i * 0.05
      rows += [f"1-yaw-:M01,{t},0,0,0,0,0,{t},{0.7 - i * 0.05},0,0,0", f"1-yaw-:M06,{t},0,0,0,0,0,{t},1.2,0,0,0"]
    path = TMP_MEDIA / "runs" / "hip.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(rows) + "\n")
    srs = analysis.series(Run(kind="hip-record", csv="runs/hip.csv"))
    self.assertEqual(sorted(srs["motors"]), ["M01", "M06"])
    self.assertEqual(len(srs["time"]), 10)
    self.assertAlmostEqual(srs["motors"]["M01"][-1], math.degrees(-0.45), places=1)
    self.assertEqual(srs["motors"]["M06"][-1], 0.0)


@override_settings(PI_CAN="")
class HipFeelCommandTests(TestCase):
  """hip-feel (2026-12-12): the joint follows the page's motor; the pitch holds the knee, roll and yaw."""

  def test_auto_joint_and_hold(self):
    k = runner.KINDS["hip-feel"]
    cmds = {}
    for label, cid in (("M01", 1), ("M06", 6), ("M02", 2), ("M03", 3)):
      m = Motor.objects.create(label=label, uid=f"bb{cid:02d}", can_id=cid)
      try:
        cmds[label] = runner.build_command(k, m, runner.clean_params(k, {}), 60)
      except runner.ParamError as e:
        cmds[label] = f"refused: {e}"
    self.assertIn("hip-feel --id 1 --ticks 4000 --joint yaw --margin", cmds["M01"])
    self.assertNotIn("--hold", cmds["M01"])
    self.assertIn("--id 6 --ticks 4000 --joint roll --margin", cmds["M06"])
    self.assertIn("--id 2 --ticks 4000 --joint pitch --hold 3,6,1 --margin", cmds["M02"])
    self.assertIn("refused", cmds["M03"])
    m2 = Motor.objects.get(label="M02")  # an explicit setting still wins
    self.assertIn("--joint pitch --hold 3 --margin", runner.build_command(k, m2, runner.clean_params(k, {"hold": "3"}), 61))


@override_settings(PI_CAN="")
class AnkleFromRecordingTests(TestCase):
  def test_from_run_flag_and_check(self):
    m = Motor.objects.create(label="M04", uid="aa04", can_id=4)
    k = runner.KINDS["ankle-swing"]
    with self.assertRaises(runner.ParamError):  # required now (2026-12-12)
      runner.clean_params(k, {})
    with self.assertRaises(runner.ParamError):
      runner.clean_params(k, {"from_run": "999"})
    Run.objects.create(pk=176, kind="foot-record", motor=m, status="done")
    Run.objects.create(pk=177, kind="wiggle", motor=m, status="done")
    with self.assertRaises(runner.ParamError):
      runner.clean_params(k, {"from_run": "177"})
    cmd = runner.build_command(k, m, runner.clean_params(k, {"from_run": "176"}), 51)
    self.assertIn("ankle-swing --id 4 --ticks 4000 --lo-id 5", cmd)
    self.assertIn("--from-csv runs/run_176.csv --save runs/run_51.csv", cmd)
    w4 = runner.KINDS["leg-walk4"]
    hip = Motor.objects.create(label="M02", uid="aa02", can_id=2)
    cmd = runner.build_command(w4, hip, runner.clean_params(w4, {"from_run": "176"}), 52)
    self.assertIn("leg-walk4 --id 2", cmd)
    self.assertIn("--from-csv runs/run_176.csv --save runs/run_52.csv", cmd)
    with self.assertRaises(runner.ParamError):
      runner.clean_params(w4, {})


@override_settings(PI_CAN="")
class Walk4LadderTests(TestCase):
  def test_command(self):
    hip = Motor.objects.create(label="M02", uid="aa02", can_id=2)
    Run.objects.create(pk=183, kind="foot-record", motor=hip, status="done")
    k = runner.KINDS["walk4-ladder"]
    self.assertTrue(k.moves)
    self.assertIn("walk4-ladder", runner.MOTOR_TESTS)
    cmd = runner.build_command(k, hip, runner.clean_params(k, {"from_run": "183"}), 60)
    self.assertIn("robstride_move.py leg-walk4 --id 2 --ticks 4000 --knee-id 3 --hi-id 4 --lo-id 5 --ladder 8,6,4,3,2,1.5,1 "
                  "--cycles 3 --kp 20.0 --ankle-kp 15.0 --rate 200 --send together --from-csv runs/run_183.csv --save runs/run_60.csv", cmd)
    cmd = runner.build_command(k, hip, runner.clean_params(k, {"from_run": "183", "rate": "50", "send": "pairs"}), 61)
    self.assertIn("--rate 50 --send pairs", cmd)  # the old adapter's way still there
    run = Run.objects.create(kind="walk4-ladder", motor=hip, status="done", result={
      "slow": 8.0, "rungs": [{"slow": 8.0, "stride_s": 6.9, "knee_peak_speed": 0.56}, {"slow": 6.0, "stride_s": 5.2, "knee_peak_speed": 0.75}]})
    with mock.patch("motors.runner.pi_status_cached", return_value={"reachable": True, "in_sync": True}):
      self.assertEqual(self.client.get(reverse("run", args=[run.pk])).status_code, 200)
      self.assertEqual(self.client.get(reverse("run_new", args=[hip.pk, "walk4-ladder"])).status_code, 200)


@mock.patch("motors.runner.pi_status_cached", new=lambda: {"reachable": True, "in_sync": True})  # no network in tests
class TestListTests(TestCase):
  """The motor page's test list (the builder 2026-12-13): an id, a version, a short description; the full description
  only on the test's own page; no 'moves the motor' tag."""

  def test_each_test_shows_its_id_version_and_one_line(self):
    from django.utils.html import escape
    m = Motor.objects.create(label="M01", uid="576030020c323817", can_id=1)
    page = self.client.get(m.get_absolute_url()).content.decode()
    for key in runner.MOTOR_TESTS + ["set-id"]:
      k = runner.KINDS[key]
      self.assertTrue(k.short and len(k.short) <= 70, key)
      self.assertIn(f"<code>{key}</code>", page)
      self.assertIn(f"v{k.version}", page)
      self.assertIn(escape(k.short), page)
    self.assertNotIn(escape(runner.KINDS["walk6-ladder"].help[:80]), page)
    self.assertNotIn("moves the motor", page)
    form = self.client.get(reverse("run_new", args=[m.pk, "walk6-ladder"])).content.decode()
    self.assertIn(escape(runner.KINDS["walk6-ladder"].help[:80]), form)  # the full description stays there

  def test_a_run_records_the_version_it_ran(self):
    m = Motor.objects.create(label="M01", uid="576030020c323817", can_id=1)
    with mock.patch.object(runner, "launch"):
      run = runner.start("status", m, {})
    self.assertEqual(run.version, runner.KINDS["status"].version)
    self.assertIn(f"v{run.version}", self.client.get(run.get_absolute_url()).content.decode())
