from django.urls import path

from . import views

urlpatterns = [
  path("phase/<int:pk>/", views.phase_update, name="phase_update"),
  path("phase/<int:pk>/step/", views.step_add, name="step_add"),
  path("step/<int:pk>/", views.step_update, name="step_update"),
  path("schedule/", views.schedule, name="schedule"),
  path("task/<int:pk>/", views.task_update, name="task_update"),
  path("bom/", views.bom, name="bom"),
  path("bom/new/", views.bom_item, name="bom_new"),
  path("bom/<int:pk>/", views.bom_item, name="bom_item"),
]
