from django.urls import path

from . import views

urlpatterns = [
  path("motors/", views.dashboard, name="dashboard"),
  path("motors/<int:pk>/", views.motor_detail, name="motor"),
  path("motors/<int:pk>/run/<str:kind>/", views.run_new, name="run_new"),
  path("run/<str:kind>/", views.run_new, name="run_new_bus"),
  path("runs/", views.runs_list, name="runs"),
  path("runs/<int:pk>/", views.run_detail, name="run"),
  path("runs/<int:pk>/poll/", views.run_poll, name="run_poll"),
  path("runs/<int:pk>/series/", views.run_series, name="run_series"),
  path("runs/<int:pk>/scale/", views.run_scale, name="run_scale"),
  path("runs/<int:pk>/note/", views.run_note, name="run_note"),
  path("intake/", views.intake, name="intake"),
  path("scan/", views.scan, name="scan"),
  path("register/", views.register, name="register"),
  path("stop/", views.stop, name="stop"),
  path("deploy/", views.deploy, name="deploy"),
  path("pi-status/", views.pi_status, name="pi_status"),
]
