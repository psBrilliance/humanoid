from django.conf import settings
from django.conf.urls.static import static
from django.contrib import admin
from django.urls import include, path

from roadmap.views import plan

urlpatterns = [
  path("admin/", admin.site.urls),
  path("prints/", include("prints.urls")),
  path("plan/", include("roadmap.urls")),
  path("", plan, name="plan"),
  path("", include("motors.urls")),
] + static(settings.MEDIA_URL, document_root=settings.MEDIA_ROOT)
