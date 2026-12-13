from django.contrib import admin

from .models import BomItem, Phase, Step


class StepInline(admin.TabularInline):
  model = Step
  extra = 0


@admin.register(Phase)
class PhaseAdmin(admin.ModelAdmin):
  list_display = ("order", "title", "status", "started", "finished")
  inlines = [StepInline]


@admin.register(BomItem)
class BomItemAdmin(admin.ModelAdmin):
  list_display = ("name", "phase", "qty", "unit_cost", "status")
  list_filter = ("status", "category", "phase")
