from django.contrib import admin

from .models import Motor, MotorEvent, Run


@admin.register(Motor)
class MotorAdmin(admin.ModelAdmin):
  list_display = ("label", "uid", "can_id", "status", "joint", "updated")


@admin.register(Run)
class RunAdmin(admin.ModelAdmin):
  list_display = ("id", "kind", "motor", "status", "created", "imported")
  list_filter = ("kind", "status", "imported")


@admin.register(MotorEvent)
class MotorEventAdmin(admin.ModelAdmin):
  list_display = ("motor", "at", "kind", "text")
