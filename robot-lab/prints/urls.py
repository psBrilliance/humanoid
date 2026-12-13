from django.urls import path

from . import views

urlpatterns = [
  path("", views.prints_list, name="prints"),
  path("new/", views.part_new, name="part_new"),
  path("sync/", views.sync, name="prints_sync"),
  path("<int:pk>/", views.part_detail, name="part"),
  path("<int:pk>/action/", views.part_action, name="part_action"),
  path("<int:pk>/hardware/", views.part_hardware, name="part_hardware"),
  path("hardware/", views.hardware_list, name="hardware"),
  path("file/<path:path>", views.cad_file, name="cad_file"),
]
