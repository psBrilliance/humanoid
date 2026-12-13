from django.contrib import admin

from .models import Hardware, Part, PartHardware, PrintJob


@admin.register(Part)
class PartAdmin(admin.ModelAdmin):
  list_display = ("code", "stage", "material", "qty_done", "qty", "status", "priority")
  list_filter = ("stage", "material", "status")


@admin.register(PrintJob)
class PrintJobAdmin(admin.ModelAdmin):
  list_display = ("part", "at", "qty", "result", "filament")


@admin.register(Hardware)
class HardwareAdmin(admin.ModelAdmin):
  list_display = ("name", "kind", "stock", "on_hand")


@admin.register(PartHardware)
class PartHardwareAdmin(admin.ModelAdmin):
  list_display = ("part", "item", "qty", "purpose")
